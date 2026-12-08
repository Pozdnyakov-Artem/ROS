import math

import cv2
import numpy as np
import pytest
from robocar_mission import finish, gate, mission

CFG = gate.GateConfig()
ROAD = (92, 88, 86)
WHITE = (245, 245, 245)
RED = (25, 43, 132)
TEAL = (122, 140, 34)


def to_pixel(forward, lateral, cfg=CFG, width=640, height=480):
    f = gate.focal(width, cfg)
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    depth = c * forward + s * cfg.camera_height
    return (width / 2 + f * lateral / depth,
            height / 2 + f * (c * cfg.camera_height - s * forward) / depth)


def road(*quads):
    """Кадр с серой дорогой и белыми четырёхугольниками на полу (вперёд, вбок)."""
    image = np.full((480, 640, 3), ROAD, np.uint8)
    for quad in quads:
        pts = np.array([to_pixel(f, la) for f, la in quad]) * 16
        cv2.fillPoly(image, [np.round(pts).astype(np.int32)], WHITE, shift=4)
    return image


def band(near, far, left=-0.16, right=0.16):
    return ((near, left), (near, right), (far, right), (far, left))


@pytest.mark.parametrize('near', [0.12, 0.30, 0.55, 0.80])
def test_stop_line_distance(near):
    d = gate.stop_line_distance(road(band(near, near + 0.04)), CFG)
    assert d == pytest.approx(near, abs=0.02)


def test_nearest_of_two_lines():
    d = gate.stop_line_distance(road(band(0.6, 0.64), band(0.3, 0.34)), CFG)
    assert d == pytest.approx(0.3, abs=0.02)


@pytest.mark.parametrize('quad', [
    band(0.3, 0.34, -0.06, 0.06),  # надпись «СТОП» уже полосы
    band(0.3, 0.6),  # широкое белое пятно, а не линия
    ((0.1, 0.18), (0.1, 0.21), (0.9, 0.21), (0.9, 0.18)),  # продольная лента
    ((0.2, -0.3), (0.23, -0.3), (0.7, 0.3), (0.67, 0.3)),  # косая лента на повороте
])
def test_not_a_stop_line(quad):
    assert gate.stop_line_distance(road(quad), CFG) is None


def test_line_out_of_range_is_ignored():
    assert gate.stop_line_distance(road(band(1.2, 1.24)), CFG) is None


def boom_frame(closed):
    image = np.full((480, 640, 3), ROAD, np.uint8)
    if closed:
        image[212:222, 280:380] = RED  # полосы опущенной стрелы чуть ниже горизонта
    else:
        image[60:190, 420:432] = RED  # поднятая стрела справа, выше горизонта
    return image


def test_boom_states():
    for closed, expected in ((True, gate.CLOSED), (False, gate.OPEN)):
        down, up, _ = gate.boom_pixels(boom_frame(closed), CFG)
        assert gate.boom_state(down, up, CFG) == expected
    down, up, bottom = gate.boom_pixels(np.full((480, 640, 3), ROAD, np.uint8), CFG)
    assert (down, up, bottom) == (0, 0, None)
    assert gate.boom_state(down, up, CFG) is None


def test_low_flag_alone_is_not_an_open_boom():
    # из шпильки полосы опущенной стрелы вне сектора, а флажок чуть выше горизонта
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[185:199, 40:52] = RED
    down, up, _ = gate.boom_pixels(image, CFG)
    assert gate.boom_state(down, up, CFG) is None


def test_red_off_the_lane_is_not_a_closed_boom():
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[230:260, 0:60] = RED
    assert gate.boom_pixels(image, CFG)[0] == 0


def test_line_distance_from_boom_row():
    # нижняя кромка стрелы в 0.55 м от камеры -> линия на line_to_boom ближе
    depression = math.atan((CFG.camera_height - CFG.boom_bottom) / 0.55)
    row = 240 + gate.focal(640, CFG) * math.tan(depression - CFG.camera_pitch)
    d = gate.boom_line_distance(int(row), 480, 640, CFG)
    assert d == pytest.approx(0.55 - CFG.line_to_boom, abs=0.02)


class FakeGate(gate.GateStation):
    """Вместо кадра в obs.image лежит готовый результат measure()."""

    def measure(self, image):
        return image


class Run:
    """Станция, путь и время: шаги с готовыми кадрами."""

    def __init__(self, station, path=0.0):
        self.station, self.path, self.t = station, path, 0.0

    def obs(self, frame, linear=0.09, angular=0.1):
        self.t += 0.1
        return mission.Observation(now=self.t, path=self.path, speed=0.0, lane_linear=linear,
                                   lane_angular=angular, image=frame, image_stamp=self.t)

    def start(self, frame):
        return self.station.should_start(self.obs(frame))

    def step(self, frame, advance=0.0, path=None, **kwargs):
        self.path = self.path + advance if path is None else path
        return self.station.step(self.obs(frame, **kwargs))


def test_gate_starts_on_near_line_only():
    run = Run(FakeGate(CFG))
    assert not run.start((1.2, None, None))
    assert not run.start((0.7, None, None))  # нужен второй кадр подряд
    assert run.start((0.69, None, None))


def test_gate_starts_on_closed_boom():
    run = Run(FakeGate(CFG))
    assert not run.start((None, gate.CLOSED, None))
    assert run.start((None, gate.CLOSED, None))


def test_gate_stops_before_line_waits_and_passes():
    # линия на пути 10.6: стоп за stop_gap до неё
    run = Run(FakeGate(CFG), path=10.0)
    run.start((0.6, gate.CLOSED, None))
    assert run.step((0.6, gate.CLOSED, None)) == (0.08, 0.1)  # подъезд медленнее полосы
    assert run.step((0.2, gate.CLOSED, None), path=10.4) == (0.08, 0.1)
    stop = 10.6 - CFG.stop_gap + 0.005
    assert run.step((10.6 - stop, gate.CLOSED, None), path=stop) == (0.0, 0.0)
    for _ in range(30):
        assert run.step((10.6 - stop, gate.CLOSED, None)) == (0.0, 0.0)
    for _ in range(CFG.open_frames - 1):
        assert run.step((10.6 - stop, gate.OPEN, None)) == (0.0, 0.0)
    assert run.step((10.6 - stop, gate.OPEN, None)) == (0.09, 0.1)
    # под стрелой её не видно: едем, пока передний край не уйдёт на pass_distance за линию
    end = 10.6 + CFG.pass_distance
    assert run.step((None, None, None), path=end - 0.01) == (0.09, 0.1)
    assert run.step((None, None, None), path=end + 0.01) is None


def test_open_boom_on_approach_means_no_stop():
    run = Run(FakeGate(CFG))
    run.start((0.7, gate.OPEN, None))
    run.start((0.7, gate.OPEN, None))
    commands = [run.step((0.7 - 0.05 * i, gate.OPEN, None), advance=0.05) for i in range(12)]
    assert all(c == (0.09, 0.1) or c == (0.08, 0.1) for c in commands)
    assert commands[-1] == (0.09, 0.1)


def test_flicker_does_not_open_and_closed_again_stops():
    run = Run(FakeGate(CFG))
    run.start((0.2, gate.CLOSED, None))
    assert run.step((0.15, gate.CLOSED, None)) == (0.0, 0.0)
    for state in (gate.OPEN, gate.OPEN, None, gate.OPEN, gate.OPEN, gate.OPEN, gate.OPEN):
        assert run.step((0.15, state, None)) == (0.0, 0.0)
    assert run.step((0.15, gate.OPEN, None)) == (0.09, 0.1)
    assert run.step((None, gate.CLOSED, None), advance=0.05) == (0.0, 0.0)


def test_same_frame_is_counted_once():
    run = Run(FakeGate(CFG))
    run.start((0.2, gate.CLOSED, None))
    run.step((0.15, gate.CLOSED, None))
    obs = run.obs((0.15, gate.OPEN, None))
    for _ in range(10):
        assert run.station.step(obs) == (0.0, 0.0)


def test_lane_lost_on_approach_stops():
    run = Run(FakeGate(CFG))
    run.start((0.7, gate.CLOSED, None))
    assert run.step((0.7, gate.CLOSED, None), linear=0.0) == (0.0, 0.0)


def test_boom_estimate_used_until_line_is_seen():
    run = Run(FakeGate(CFG))
    run.start((None, gate.CLOSED, 0.9))
    assert run.station.line_path == pytest.approx(0.9)
    run.step((0.5, gate.CLOSED, 0.7))
    run.step((None, gate.CLOSED, 0.2))  # после линии оценка по стреле не нужна
    assert run.station.line_path == pytest.approx(0.5)


def test_bad_gate_config_rejected():
    with pytest.raises(ValueError):
        gate.GateConfig(stop_gap=0.9).validate()
    with pytest.raises(ValueError):
        gate.GateConfig(open_pixels=40).validate()


def teal_frame(rows):
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[480 - rows:] = TEAL
    return image


def test_zone_fraction():
    cfg = finish.FinishConfig()
    assert finish.zone_fraction(teal_frame(120), cfg) == pytest.approx(1.0)
    assert finish.zone_fraction(teal_frame(0), cfg) == 0.0
    side = np.full((480, 640, 3), ROAD, np.uint8)
    side[200:480, :150] = TEAL  # зона сбоку, как от шлагбаума
    assert finish.zone_fraction(side, cfg) == 0.0


def finish_run(cfg, frames, step=0.1):
    """Пройти FINISH по кадрам; вернуть путь, на котором станция закончилась."""
    station = finish.FinishStation(cfg)
    run = Run(station, path=5.0)
    assert run.start(frames[0])
    for frame in frames:
        if run.step(frame, advance=step) is None:
            return run.path - 5.0
    return None


def test_finish_stops_after_teal():
    cfg = finish.FinishConfig(min_path=1.0, stop_after=0.3, max_path=3.0)
    frames = [teal_frame(0)] * 15 + [teal_frame(100)] * 20
    # бирюза с пути 1.6, второй кадр подряд на 1.7
    assert finish_run(cfg, frames) == pytest.approx(1.7 + 0.3, abs=0.11)


def test_finish_ignores_teal_before_min_path():
    cfg = finish.FinishConfig(min_path=1.0, stop_after=0.3, max_path=3.0)
    frames = [teal_frame(100)] * 5 + [teal_frame(0)] * 12 + [teal_frame(100)] * 20
    assert finish_run(cfg, frames) == pytest.approx(1.9 + 0.3, abs=0.11)


def test_finish_falls_back_to_path():
    cfg = finish.FinishConfig(min_path=1.0, stop_after=0.3, max_path=2.0)
    assert finish_run(cfg, [teal_frame(0)] * 40) == pytest.approx(2.0, abs=0.11)


def test_gate_then_finish_ends_attempt():
    gate_station = FakeGate(CFG)
    fin = finish.FinishStation(finish.FinishConfig(min_path=0.5, stop_after=0.2, max_path=2.0))
    m = mission.Mission(mission.MissionConfig(), [gate_station, fin], state='GATE')
    run = Run(gate_station)
    seq = [(0.5, gate.OPEN, None)] * 8 + [(None, None, None)] * 30
    for frame in seq:
        m.path = run.path
        m.step(run.obs(frame))
        run.path += 0.05
    assert m.state == 'FINISH'
    for _ in range(40):
        run.path += 0.05
        m.path = run.path
        m.step(run.obs(teal_frame(100)))
    assert m.state == mission.DONE
    assert m.step(run.obs(teal_frame(100))) == (0.0, 0.0)
