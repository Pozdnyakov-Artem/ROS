import numpy as np
import pytest
from robocar_mission import light, mission

CFG = mission.MissionConfig(green_frames=3, runup_speed=0.3, brake_distance=1.0,
                            stop_time=1.5)


def drive(m, distance, step=0.05, start=0.0):
    x = start
    while x < start + distance - 1e-9:
        x += step
        m.on_odom(0.0, x, 0.0, 0.3)
    return x


def test_waits_on_red_and_yellow():
    m = mission.Mission(CFG)
    for state in ('red', 'yellow', None, 'red'):
        m.on_light(state)
    assert m.state == mission.WAIT_GREEN
    assert m.command(0.0, 0.1, 0.2) == (0.0, 0.0)


def test_needs_consecutive_green_frames():
    m = mission.Mission(CFG)
    for state in ('green', 'green', 'red', 'green', 'green'):
        m.on_light(state)
    assert m.state == mission.WAIT_GREEN
    m.on_light('green')
    assert m.state == mission.RUNUP


def started():
    m = mission.Mission(CFG)
    m.on_odom(0.0, 0.0, 0.0, 0.0)
    for _ in range(3):
        m.on_light('green')
    return m


def test_runup_uses_runup_speed_and_lane_steering():
    m = started()
    assert m.command(1.0, 0.09, -0.2) == (0.3, -0.2)


def test_stops_at_brake_distance_then_continues():
    m = started()
    drive(m, 0.95)
    assert m.command(10.0, 0.09, 0.0)[0] == 0.3
    drive(m, 0.05, start=0.95)
    assert m.command(10.1, 0.09, 0.0) == (0.0, 0.0)
    assert m.state == mission.BRAKE_STOP
    # робот ещё тормозит: время стоянки не идёт
    m.on_odom(10.3, 1.02, 0.0, 0.05)
    assert m.command(12.0, 0.09, 0.1) == (0.0, 0.0)
    m.on_odom(10.5, 1.03, 0.0, 0.0)
    assert m.command(11.9, 0.09, 0.1) == (0.0, 0.0)
    assert m.command(12.0, 0.09, 0.1) == (0.09, 0.1)
    assert m.state == mission.CRUISE


def test_path_not_counted_before_green():
    m = mission.Mission(CFG)
    drive(m, 5.0)
    for _ in range(3):
        m.on_light('green')
    assert m.path == 0.0


def test_lane_lost_gives_zero_even_on_runup():
    m = started()
    assert m.command(1.0, 0.0, 0.0) == (0.0, 0.0)


def test_bad_config_rejected():
    with pytest.raises(ValueError):
        mission.MissionConfig(stop_margin=5.0).validate()
    with pytest.raises(ValueError):
        mission.Mission(CFG, state='FLY')


def image_with_lamp(bgr):
    image = np.full((480, 640, 3), 60, np.uint8)
    image[175:182, 196:203] = bgr
    return image


@pytest.mark.parametrize('bgr, expected', [
    ((97, 97, 255), 'red'),
    ((77, 242, 255), 'yellow'),
    ((174, 255, 97), 'green'),
])
def test_lamp_color(bgr, expected):
    cfg = light.LightConfig()
    counts = light.light_counts(light.top_part(image_with_lamp(bgr), cfg), cfg)
    assert light.light_state(counts, cfg) == expected


def test_teal_lane_below_horizon_is_not_green():
    cfg = light.LightConfig()
    image = np.full((480, 640, 3), 60, np.uint8)
    image[250:, :] = (122, 140, 34)  # бирюзовая полоса разгона
    assert light.light_state(light.light_counts(light.top_part(image, cfg), cfg), cfg) is None


def test_rgb8_message_with_row_padding_is_decoded():
    from types import SimpleNamespace

    from robocar_mission.node import top_bgr

    bgr = image_with_lamp((174, 255, 97))
    rgb = bgr[..., ::-1]
    padded = np.zeros((480, 640 * 3 + 8), np.uint8)
    padded[:, :640 * 3] = rgb.reshape(480, -1)
    msg = SimpleNamespace(encoding='rgb8', height=480, width=640, step=640 * 3 + 8,
                          data=padded.tobytes())
    cfg = light.LightConfig()
    top = top_bgr(msg, cfg.top_fraction)
    assert light.light_state(light.light_counts(top, cfg), cfg) == 'green'
