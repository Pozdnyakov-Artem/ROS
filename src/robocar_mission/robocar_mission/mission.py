"""Стейт-машина заезда без ROS: старт по зелёному, торможение и станции трассы."""

from dataclasses import dataclass
import math

WAIT_GREEN = 'WAIT_GREEN'
RUNUP = 'RUNUP'
BRAKE_STOP = 'BRAKE_STOP'
CRUISE = 'CRUISE'
DONE = 'DONE'
BASE_STATES = (WAIT_GREEN, RUNUP, BRAKE_STOP, CRUISE, DONE)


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


@dataclass
class Observation:
    """Всё, что видит стейт-машина на одном шаге (время ROS, СИ, base_link)."""

    now: float
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    speed: float = 0.0
    # путь по одометрии от зелёного сигнала
    path: float = 0.0
    # команда регулятора полосы и его ошибка (None — полоса потеряна)
    lane_linear: float = 0.0
    lane_angular: float = 0.0
    lane_error: float = None
    # курс по гироскопу (интеграл угловой скорости, без привязки к миру), None — нет IMU;
    # на разворотах на месте точнее курса одометрии
    gyro_yaw: float = None
    # точки лидара в base_link, массив (N, 2) или None
    scan_xy: object = None
    scan_stamp: float = None
    # последний кадр камеры BGR (np.ndarray) или None
    image: object = None
    image_stamp: float = None


class Station:
    """Станция трассы: включается по наблюдениям и ведёт робота до завершения."""

    name = 'STATION'
    # после последней станции (финиш) робот стоит до конца попытки
    final = False

    def should_start(self, obs):
        return False

    def step(self, obs):
        """(linear, angular) или None, когда станция пройдена."""
        return None


class Mission:

    def __init__(self, cfg, stations=(), state=WAIT_GREEN, min_paths=(), gaps=()):
        self.cfg = cfg
        self.stations = list(stations)
        # станция может начаться не раньше min_paths[i] м пути от старта и не раньше gaps[i] м
        # после конца предыдущей: детекторы станций смотрят только в кадр и могут ошибиться
        # далеко от своего места; в отладочном старте со станции ограничения не действуют
        self.min_paths = list(min_paths) or [0.0] * len(self.stations)
        self.gaps = list(gaps) or [0.0] * len(self.stations)
        if len(self.min_paths) != len(self.stations) or len(self.gaps) != len(self.stations):
            raise ValueError('min_paths и gaps должны быть по одному на станцию')
        self.guards = state == WAIT_GREEN
        self.prev_end = 0.0
        names = [s.name for s in self.stations]
        if state not in BASE_STATES and state not in names:
            raise ValueError(f'неизвестное состояние {state}')
        self.next = 0
        self.active = None
        if state in names:
            # отладка одной станции: сразу едем по полосе и ждём её начала
            self.next = names.index(state)
            state = CRUISE
        self.base = state
        self.green_seen = 0
        self.path = 0.0
        self.last_xy = None
        self.stop_since = None

    @property
    def state(self):
        return self.active.name if self.active is not None else self.base

    def on_light(self, light):
        if self.base != WAIT_GREEN:
            return
        self.green_seen = self.green_seen + 1 if light == 'green' else 0
        if self.green_seen >= self.cfg.green_frames:
            self.base = RUNUP
            self.path = 0.0

    def on_odom(self, now, x, y, speed):
        # путь считается после зелёного
        if self.base not in (WAIT_GREEN, DONE) and self.last_xy is not None:
            self.path += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        # время стоянки отсчитывается с момента, когда робот действительно встал
        if self.base == BRAKE_STOP and self.stop_since is None \
                and abs(speed) < self.cfg.still_speed:
            self.stop_since = now

    def step(self, obs):
        """Команда (linear, angular) на этом шаге."""
        obs.path = self.path
        if self.base == RUNUP and self.path >= self.cfg.brake_distance - self.cfg.stop_margin:
            self.base = BRAKE_STOP
            self.stop_since = None
        if self.base == BRAKE_STOP and self.stop_since is not None \
                and obs.now - self.stop_since >= self.cfg.stop_time:
            self.base = CRUISE
        if self.base in (WAIT_GREEN, BRAKE_STOP, DONE):
            return 0.0, 0.0
        if self.base == RUNUP:
            if obs.lane_linear <= 0.0:
                return 0.0, 0.0  # регулятор потерял полосу
            return self.cfg.runup_speed, obs.lane_angular
        return self.cruise(obs)

    def allowed(self, i):
        if not self.guards:
            return True
        return self.path >= self.min_paths[i] and self.path - self.prev_end >= self.gaps[i]

    def cruise(self, obs):
        if self.active is None and self.next < len(self.stations) and self.allowed(self.next) \
                and self.stations[self.next].should_start(obs):
            self.active = self.stations[self.next]
        if self.active is not None:
            command = self.active.step(obs)
            if command is not None:
                return command
            if self.active.final:
                self.base = DONE
            self.active = None
            self.next += 1
            self.prev_end = self.path
            if self.base == DONE:
                return 0.0, 0.0
        if obs.lane_linear <= 0.0:
            return 0.0, 0.0
        return obs.lane_linear, obs.lane_angular
