import math

import pytest
from robocar_safety import gate

LIMITS = gate.Limits()
NOW = 10.0


def reason(**kwargs):
    values = {'now': NOW, 'frame_stamp': NOW - 0.1, 'scan_stamp': NOW - 0.1,
              'front_min': 1.0, 'command_time': NOW - 0.05, 'command': (0.2, 0.1),
              'limits': LIMITS}
    values.update(kwargs)
    return gate.stop_reason(**values)


def test_all_fresh_passes():
    assert reason() == ''


@pytest.mark.parametrize('kwargs, expected', [
    ({'frame_stamp': None}, gate.CAMERA_MISSING),
    ({'frame_stamp': NOW - 0.41}, gate.CAMERA_STALE),
    ({'frame_stamp': NOW + 1.0}, gate.CAMERA_STALE),
    ({'scan_stamp': None}, gate.SCAN_STALE),
    ({'scan_stamp': NOW - 0.6}, gate.SCAN_STALE),
    ({'front_min': 0.34}, gate.OBSTACLE),
    ({'command_time': None}, gate.COMMAND_TIMEOUT),
    ({'command_time': NOW - 0.31}, gate.COMMAND_TIMEOUT),
    ({'command': (math.nan, 0.0)}, gate.NON_FINITE),
    ({'command': (0.1, math.inf)}, gate.NON_FINITE),
])
def test_each_reason(kwargs, expected):
    assert reason(**kwargs) == expected


def test_frame_age_boundary():
    assert reason(frame_stamp=NOW - 0.399) == ''
    assert reason(frame_stamp=NOW - 0.401) == gate.CAMERA_STALE


def test_camera_has_priority_over_obstacle():
    assert reason(frame_stamp=NOW - 1.0, front_min=0.1) == gate.CAMERA_STALE


def scan(ranges):
    n = len(ranges)
    return {'ranges': ranges, 'angle_min': -math.pi, 'angle_increment': 2 * math.pi / n,
            'range_min': 0.05, 'range_max': 12.0}


def test_front_sector_is_around_pi_for_rotated_lidar():
    ranges = [5.0] * 720
    ranges[0] = 0.2    # угол -pi: впереди робота
    ranges[360] = 0.1  # угол 0: сзади робота
    assert gate.front_min_range(**scan(ranges), forward_angle=math.pi,
                                half_width=0.35) == pytest.approx(0.2)


def test_sector_wraps_around_pi():
    ranges = [5.0] * 720
    ranges[719] = 0.3  # угол около +pi
    assert gate.front_min_range(**scan(ranges), forward_angle=math.pi,
                                half_width=0.35) == pytest.approx(0.3)


def test_invalid_ranges_are_ignored():
    ranges = [math.inf] * 720
    ranges[0] = 0.01  # ближе range_min
    ranges[1] = math.nan
    assert gate.front_min_range(**scan(ranges), forward_angle=math.pi,
                                half_width=0.35) == math.inf


def test_side_obstacle_outside_sector():
    ranges = [5.0] * 720
    ranges[540] = 0.1  # угол pi/2: сбоку
    assert gate.front_min_range(**scan(ranges), forward_angle=math.pi,
                                half_width=0.35) == 5.0


def test_bad_limits_rejected():
    with pytest.raises(ValueError):
        gate.Limits(max_frame_age=0.0).validate()
