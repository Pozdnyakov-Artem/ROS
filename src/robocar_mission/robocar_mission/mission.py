"""Стейт-машина заезда без ROS: старт по зелёному и остановка в зоне торможения."""

from dataclasses import dataclass
import math

WAIT_GREEN = 'WAIT_GREEN'
RUNUP = 'RUNUP'
BRAKE_STOP = 'BRAKE_STOP'
CRUISE = 'CRUISE'
STATES = (WAIT_GREEN, RUNUP, BRAKE_STOP, CRUISE)


@dataclass(frozen=True)
class MissionConfig:
    green_frames: int = 3
    runup_speed: float = 0.28
    # путь от старта до середины зоны торможения для ведущей оси, м
    brake_distance: float = 2.72
    # команда стоп раньше цели на тормозной путь, м
    stop_margin: float = 0.0
    # сколько стоять после полной остановки (регламент: не меньше 1 с)
    stop_time: float = 1.5
    still_speed: float = 0.005

    def validate(self):
        if self.green_frames < 1:
            raise ValueError('green_frames должен быть не меньше 1')
        values = (self.runup_speed, self.brake_distance, self.stop_time, self.still_speed)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('скорость, дистанция и время стоянки должны быть положительными')
        if not 0 <= self.stop_margin < self.brake_distance:
            raise ValueError('stop_margin вне [0, brake_distance)')


class Mission:

    def __init__(self, cfg, state=WAIT_GREEN):
        if state not in STATES:
            raise ValueError(f'неизвестное состояние {state}')
        self.cfg = cfg
        self.state = state
        self.green_seen = 0
        self.path = 0.0
        self.last_xy = None
        self.stop_since = None

    def on_light(self, light):
        if self.state != WAIT_GREEN:
            return
        self.green_seen = self.green_seen + 1 if light == 'green' else 0
        if self.green_seen >= self.cfg.green_frames:
            self.state = RUNUP
            self.path = 0.0

    def on_odom(self, now, x, y, speed):
        # путь считается только на разгоне, от момента зелёного
        if self.state == RUNUP and self.last_xy is not None:
            self.path += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        # время стоянки отсчитывается с момента, когда робот действительно встал
        if self.state == BRAKE_STOP and self.stop_since is None \
                and abs(speed) < self.cfg.still_speed:
            self.stop_since = now

    def command(self, now, lane_linear, lane_angular):
        """Команда по команде регулятора полосы; now — время ROS в секундах."""
        if self.state == RUNUP and self.path >= self.cfg.brake_distance - self.cfg.stop_margin:
            self.state = BRAKE_STOP
            self.stop_since = None
        if self.state == BRAKE_STOP and self.stop_since is not None \
                and now - self.stop_since >= self.cfg.stop_time:
            self.state = CRUISE
        if self.state in (WAIT_GREEN, BRAKE_STOP):
            return 0.0, 0.0
        if lane_linear <= 0.0:
            return 0.0, 0.0  # регулятор потерял полосу
        if self.state == RUNUP:
            return self.cfg.runup_speed, lane_angular
        return lane_linear, lane_angular
