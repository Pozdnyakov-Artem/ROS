"""Финиш: после шлагбаума по полосе до клетчатой стартовой полосы или зоны разгона, стоп."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from robocar_mission.mission import Station


@dataclass(frozen=True)
class FinishConfig:
    # камера robocar: впереди оси колёс, высота над полом, наклон вниз, угол обзора
    camera_x: float = 0.06
    camera_height: float = 0.103
    camera_pitch: float = 0.20
    camera_hfov: float = 2.0071286
    # клетчатая полоса поперёк дороги (финишный створ — её середина): белые клетки — светлее
    # середины между самым тёмным и самым светлым на своей строке (свет в комнате меняется),
    # не темнее white_min_value и не насыщеннее white_max_saturation; на строке с клетками
    # разница светлого и тёмного не меньше min_contrast
    white_min_value: int = 90
    white_max_saturation: int = 140
    min_contrast: int = 40
    # где искать: дальность от камеры по полу, м; полуширина просмотра поперёк, м
    checker_near: float = 0.06
    checker_far: float = 0.40
    checker_half_width: float = 0.16
    # робот может подъехать к полосе под углом: перебор наклонов строк, рад
    checker_max_angle: float = 0.24
    checker_angles: int = 5
    # строка клеток: столько смен белое/тёмное поперёк и доля белого в этих пределах
    min_transitions: int = 4
    white_fraction: tuple = (0.2, 0.8)
    # клетки поперёк дороги шириной square_width (м): внутренние отрезки строки (кроме крайних,
    # обрезанных краем просмотра) все такой ширины — блики, складки и надписи так не выглядят
    square_width: tuple = (0.03, 0.08)
    # второй ряд клеток через square_length (м) — тот же узор наоборот (корреляция строк
    # не больше -min_anticorrelation)
    square_length: tuple = (0.02, 0.08)
    min_anticorrelation: float = 0.5
    checker_frames: int = 2
    # от ближнего края полосы до створа (середины полосы), м
    line_offset: float = 0.036
    # ось колёс встаёт за створом на stop_beyond (задний край корпуса в 0.213 м за осью)
    stop_beyond: float = 0.45
    # зона разгона сразу за створом (HSV; в симуляторе бирюзовая, на трассе тёмно-зелёная)
    zone_lower: tuple = (78, 100, 60)
    zone_upper: tuple = (98, 255, 255)
    # низ кадра посередине: пол в 6-9 см перед камерой
    roi_top: float = 0.83
    roi_left: float = 0.3
    roi_right: float = 0.7
    zone_fraction: float = 0.6
    zone_frames: int = 2
    # от кадра с зоной под камерой до команды стоп
    stop_after: float = 0.35
    # с начала станции (робот под стрелой): зону раньше видно только сбоку; клетки узнаются
    # надёжнее (на всём круге без ложных), их ищем раньше — запас на ошибку одометрии
    min_path: float = 1.2
    checker_min_path: float = 0.8
    # ничего не увидели — стоп через max_path от начала станции (ещё до зоны торможения)
    max_path: float = 3.4

    def validate(self):
        bounds = (self.zone_lower, self.zone_upper)
        if any(len(b) != 3 for b in bounds) or not all(
                0 <= lo <= hi <= top for lo, hi, top in zip(*bounds, (179, 255, 255))):
            raise ValueError('zone_lower/zone_upper — HSV, H 0..179, S и V 0..255')
        if not 0 <= self.min_contrast <= 255:
            raise ValueError('min_contrast в 0..255')
        if not (0 <= self.roi_top < 1 and 0 <= self.roi_left < self.roi_right <= 1):
            raise ValueError('окно зоны вне кадра')
        if not 0 < self.zone_fraction <= 1 or min(self.zone_frames, self.checker_frames) < 1:
            raise ValueError('zone_fraction вне (0, 1] или число кадров < 1')
        if not 0 < self.checker_near < self.checker_far or self.checker_half_width <= 0:
            raise ValueError('нужно 0 < checker_near < checker_far, checker_half_width > 0')
        if not 0 < self.square_width[0] < self.square_width[1] \
                or not 0 < self.square_length[0] < self.square_length[1] \
                or not 0 <= self.white_fraction[0] < self.white_fraction[1] <= 1:
            raise ValueError('square_width, square_length и white_fraction — возрастающие пары')
        if self.checker_angles < 1 or self.min_transitions < 2 \
                or not 0 < self.min_anticorrelation <= 1:
            raise ValueError('checker_angles >= 1, min_transitions >= 2, '
                             'min_anticorrelation в (0, 1]')
        values = (self.min_path, self.checker_min_path, self.stop_after, self.max_path,
                  self.stop_beyond, self.line_offset, self.camera_height)
        if not all(math.isfinite(v) and v >= 0 for v in values) \
                or max(self.min_path, self.checker_min_path) >= self.max_path:
            raise ValueError('нужно 0 <= min_path, checker_min_path < max_path, расстояния >= 0')


def zone_fraction(image, cfg):
    """Доля пикселей цвета зоны разгона в нижней середине кадра (BGR)."""
    height, width = image.shape[:2]
    roi = image[int(cfg.roi_top * height):, int(cfg.roi_left * width):int(cfg.roi_right * width)]
    if roi.size == 0:
        return 0.0
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(cfg.zone_lower, np.uint8),
                       np.array(cfg.zone_upper, np.uint8))
    return float(np.count_nonzero(mask)) / mask.size


LATERAL_STEP = 0.01


def checker_grid(shape, cfg, step=0.005, lateral_step=LATERAL_STEP):
    """Пиксели точек пола для поиска клеток: дальности и (строки, столбцы, видимость)."""
    # массивы (наклон, дальность, поперёк); строка с наклоном a идёт по линии
    # вперёд = d + поперёк * tan(a)
    height, width = shape[:2]
    f = width / 2 / math.tan(cfg.camera_hfov / 2)
    dist = np.arange(cfg.checker_near, cfg.checker_far + 1e-9, step)
    lat = np.arange(-cfg.checker_half_width, cfg.checker_half_width + 1e-9, lateral_step)
    angles = np.linspace(-cfg.checker_max_angle, cfg.checker_max_angle, cfg.checker_angles) \
        if cfg.checker_angles > 1 else np.zeros(1)
    a, d, la = np.meshgrid(angles, dist, lat, indexing='ij')
    fwd = d + la * np.tan(a)
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    depth = c * fwd + s * cfg.camera_height
    ok = depth > 1e-3
    depth = np.where(ok, depth, 1.0)
    u = width / 2 + f * la / depth
    v = height / 2 + f * (c * cfg.camera_height - s * fwd) / depth
    cols, rows = np.floor(u).astype(int), np.floor(v).astype(int)
    seen = ok & (fwd > 0) & (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
    return dist, np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1), seen


def white_mask(bgr, cfg):
    """Светлые ненасыщенные пиксели (без сравнения со строкой)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return (hsv[..., 1] <= cfg.white_max_saturation) & (hsv[..., 2] >= cfg.white_min_value)


def checker_white(image, cfg, grid):
    """Белые клетки в точках сетки: светлее середины своей строки (наклон, дальность)."""
    _, rows, cols, seen = grid
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    v = hsv[..., 2][rows, cols].astype(np.int16)
    s = hsv[..., 1][rows, cols]
    low = np.where(seen, v, 255).min(axis=2, keepdims=True)
    high = np.where(seen, v, 0).max(axis=2, keepdims=True)
    return seen & (2 * v > low + high) & (high - low >= cfg.min_contrast) \
        & (v >= cfg.white_min_value) & (s <= cfg.white_max_saturation)


def even_runs(white, seen, cfg):
    """Внутренние отрезки строки (светлые и тёмные) — все шириной с клетку, их не меньше трёх."""
    values = white[seen].astype(np.int8)
    edges = np.flatnonzero(np.diff(values)) + 1
    widths = np.diff(edges) * LATERAL_STEP
    lo, hi = cfg.square_width
    return len(widths) >= 3 and bool(np.all((widths >= lo - 1e-9) & (widths <= hi + 1e-9)))


def checker_distance(image, cfg, grid=None):
    """Дальность от камеры до ближнего края клетчатой полосы по полу, м, или None."""
    grid = grid if grid is not None else checker_grid(image.shape, cfg)
    dist, _, _, seen = grid
    white = checker_white(image, cfg, grid)
    step = dist[1] - dist[0] if len(dist) > 1 else 1.0
    lo = max(1, int(round(cfg.square_length[0] / step)))
    hi = max(lo, int(round(cfg.square_length[1] / step)))
    # вблизи края кадра строка видна не целиком: считаем по видимой части
    count = seen.sum(axis=2)
    both = seen[..., 1:] & seen[..., :-1]
    flips = np.count_nonzero((white[..., 1:] != white[..., :-1]) & both, axis=2)
    share = white.sum(axis=2) / np.maximum(count, 1)
    rows_ok = (count >= 0.7 * seen.shape[2]) & (flips >= cfg.min_transitions) \
        & (share >= cfg.white_fraction[0]) & (share <= cfg.white_fraction[1])
    for k, i in zip(*np.nonzero(rows_ok)):
        rows_ok[k, i] = even_runs(white[k, i], seen[k, i], cfg)
    sign = np.where(seen, np.where(white, 1.0, -1.0), 0.0)
    best = None
    for k in range(white.shape[0]):
        for i in np.flatnonzero(rows_ok[k]):
            if best is not None and dist[i] >= best:
                break
            if i == 0 or rows_ok[k, i - 1]:
                continue  # ближний край обрезан началом просмотра: дальность неизвестна
            j = np.arange(i + lo, min(i + hi, len(dist) - 1) + 1)
            j = j[rows_ok[k, j]]
            if len(j) and (sign[k, j] @ sign[k, i]).min() / count[k, i] \
                    <= -cfg.min_anticorrelation:
                best = float(dist[i])
                break
    return best


class FinishStation(Station):
    """Последняя станция: по полосе до финиша, стоп за створом, дальше стоим."""

    name = 'FINISH'
    Config = FinishConfig
    final = True

    def __init__(self, cfg):
        self.cfg = cfg
        self.start_path = None
        self.stop_path = None
        self.by_checker = False
        self.stamp = None
        self.grid = None
        self.grid_shape = None
        self.checker = 0
        self.zone = 0
        self.note = ''

    def should_start(self, obs):
        # следующая после шлагбаума: начинается сразу
        if self.start_path is None:
            self.start_path = obs.path
        return True

    def look(self, obs, travelled):
        cfg = self.cfg
        if self.grid_shape != obs.image.shape[:2]:
            self.grid = checker_grid(obs.image.shape, cfg)
            self.grid_shape = obs.image.shape[:2]
        near = None
        if travelled >= cfg.checker_min_path:
            near = checker_distance(obs.image, cfg, self.grid)
        self.checker = self.checker + 1 if near is not None else 0
        if self.checker >= cfg.checker_frames:
            # кадр снят чуть раньше шага: поправка пути на задержку
            lag = 0.0 if obs.image_stamp is None else max(0.0, obs.now - obs.image_stamp)
            line = obs.path - lag * max(0.0, obs.speed) + cfg.camera_x + near + cfg.line_offset
            stop = line + cfg.stop_beyond
            # ближе к полосе оценка точнее; далёкий скачок — уже не та полоса
            if not self.by_checker:
                self.note = f'клетчатая полоса в {near:.2f} м от камеры через {travelled:.2f} м'
            if not self.by_checker or abs(stop - self.stop_path) < 0.15:
                self.stop_path = stop
                self.by_checker = True
        if self.stop_path is None and travelled >= cfg.min_path:
            seen = zone_fraction(obs.image, cfg) >= cfg.zone_fraction
            self.zone = self.zone + 1 if seen else 0
            if self.zone >= cfg.zone_frames:
                self.stop_path = obs.path + cfg.stop_after
                self.note = f'зона разгона через {travelled:.2f} м'

    def step(self, obs):
        cfg = self.cfg
        travelled = obs.path - self.start_path
        if obs.image is not None and obs.image_stamp != self.stamp:
            self.stamp = obs.image_stamp
            early = min(cfg.min_path, cfg.checker_min_path)
            if travelled >= early and (self.stop_path is None or self.by_checker):
                self.look(obs, travelled)
        if self.stop_path is None and travelled >= cfg.max_path:
            self.stop_path = obs.path
            self.note = f'ни полосы, ни зоны не увидел, стоп через {travelled:.2f} м'
        if self.stop_path is not None and obs.path >= self.stop_path:
            return None
        if obs.lane_linear <= 0.0:
            return 0.0, obs.lane_angular
        return obs.lane_linear, obs.lane_angular
