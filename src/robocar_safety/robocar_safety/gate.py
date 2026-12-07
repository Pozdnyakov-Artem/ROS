"""Логика защитного останова без ROS: возраст данных, препятствие впереди, команда."""

from dataclasses import dataclass
import math

CAMERA_MISSING = 'camera_missing'
CAMERA_STALE = 'camera_stale'
SCAN_STALE = 'scan_stale'
OBSTACLE = 'obstacle'
COMMAND_TIMEOUT = 'command_timeout'
NON_FINITE = 'non_finite'


@dataclass(frozen=True)
class Limits:
    max_frame_age: float = 0.4
    max_scan_age: float = 0.5
    obstacle_distance: float = 0.35
    command_timeout: float = 0.3
    # метка может немного опережать часы узла (разные процессы)
    future_tolerance: float = 0.05

    def validate(self):
        values = (self.max_frame_age, self.max_scan_age, self.obstacle_distance,
                  self.command_timeout)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('пороги должны быть конечными и положительными')
        if not (math.isfinite(self.future_tolerance) and self.future_tolerance >= 0):
            raise ValueError('future_tolerance должен быть неотрицательным')


def corridor_min_range(ranges, angle_min, angle_increment, range_min, range_max,
                       laser_x, laser_yaw, front_x, half_width):
    """Минимальная дальность лидара среди точек в коридоре перед корпусом."""
    # точка скана переводится в base_link (лидар в laser_x, повёрнут на laser_yaw)
    # и учитывается, если |y| <= half_width и она не позади переднего края front_x
    best = math.inf
    c, s = math.cos(laser_yaw), math.sin(laser_yaw)
    for i, value in enumerate(ranges):
        if not math.isfinite(value) or value < range_min or value > range_max:
            continue
        angle = angle_min + i * angle_increment
        lx, ly = value * math.cos(angle), value * math.sin(angle)
        x = laser_x + c * lx - s * ly
        y = s * lx + c * ly
        if abs(y) <= half_width and x >= front_x - 0.02:
            best = min(best, value)
    return best


def _fresh(now, stamp, max_age, limits):
    if stamp is None:
        return False
    age = now - stamp
    return -limits.future_tolerance <= age <= max_age


def stop_reason(now, frame_stamp, scan_stamp, front_min, command_time, command, limits):
    """Причина останова или '' если команду можно пропустить."""
    # время в секундах по одним часам ROS, command = (linear_x, angular_z),
    # порядок проверок задаёт приоритет причины
    if frame_stamp is None:
        return CAMERA_MISSING
    if not _fresh(now, frame_stamp, limits.max_frame_age, limits):
        return CAMERA_STALE
    if not _fresh(now, scan_stamp, limits.max_scan_age, limits):
        return SCAN_STALE
    if front_min < limits.obstacle_distance:
        return OBSTACLE
    if not _fresh(now, command_time, limits.command_timeout, limits):
        return COMMAND_TIMEOUT
    if not all(math.isfinite(v) for v in command):
        return NON_FINITE
    return ''
