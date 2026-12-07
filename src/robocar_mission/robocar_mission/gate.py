"""Шлагбаум: стоп-линия и положение стрелы по кадру, остановка перед линией и проезд."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from robocar_mission.mission import Station

APPROACH = 'approach'
WAIT = 'wait'
PASS = 'pass'
CLOSED = 'closed'
OPEN = 'open'


@dataclass(frozen=True)
class GateConfig:
    # камера robocar: высота над полом, наклон вниз, горизонтальный угол обзора
    camera_height: float = 0.103
    camera_pitch: float = 0.20
    camera_hfov: float = 2.0071286
    # белая разметка
    white_min_value: int = 200
    white_max_saturation: int = 60
    # стоп-линия: на одной дальности белая почти вся полоса шириной 2 * line_half_width
    # (надпись «СТОП» и продольные ленты так не выглядят)
    line_half_width: float = 0.12
    line_min_fraction: float = 0.7
    line_max_thickness: float = 0.10
    line_max_distance: float = 0.95
    # красные полосы и флажок стрелы
    red_hue: tuple = (0, 8, 170, 179)
    red_min_saturation: int = 100
    red_min_value: int = 60
    # опущенная стрела (5 см над полом) ниже камеры: её красное видно ниже горизонта
    # хотя бы на boom_min_depression рад и не дальше boom_max_bearing рад от оси
    boom_min_depression: float = 0.026
    boom_max_bearing: float = 0.6
    # поднятая стрела (до 0.41 м) — красное выше горизонта на raised_min_elevation рад;
    # флажок опущенной стрелы (0.17 м) так высоко не виден
    raised_min_elevation: float = 0.17
    closed_pixels: int = 30
    open_pixels: int = 3
    raised_pixels: int = 20
    # дальность до стрелы по нижней кромке красного, если линию не видно
    boom_bottom: float = 0.042
    line_to_boom: float = 0.39
    # станция начинается, когда линия ближе start_distance или видна опущенная стрела
    start_distance: float = 0.8
    start_frames: int = 2
    approach_speed: float = 0.08
    # передний край останавливается за stop_gap до ближней кромки линии
    stop_gap: float = 0.17
    # кадров подряд с поднятой стрелой, чтобы ехать
    open_frames: int = 5
    # проезд закончен, когда передний край ушёл за линию на pass_distance
    pass_distance: float = 0.8

    def validate(self):
        positive = (self.camera_height, self.camera_hfov, self.line_half_width,
                    self.line_max_thickness, self.line_max_distance, self.boom_max_bearing,
                    self.raised_min_elevation,
                    self.start_distance, self.approach_speed, self.stop_gap,
                    self.pass_distance, self.line_to_boom)
        if not all(math.isfinite(v) and v > 0 for v in positive):
            raise ValueError('геометрия, скорость и дистанции шлагбаума должны быть > 0')
        if not 0 < self.line_min_fraction <= 1:
            raise ValueError('line_min_fraction вне (0, 1]')
        if not 0 <= self.boom_bottom < self.camera_height:
            raise ValueError('boom_bottom должен быть ниже камеры')
        if not self.stop_gap < self.start_distance <= self.line_max_distance:
            raise ValueError('нужно stop_gap < start_distance <= line_max_distance')
        if len(self.red_hue) % 2 or not all(0 <= h <= 179 for h in self.red_hue):
            raise ValueError('red_hue задаётся парами в 0..179')
        if min(self.start_frames, self.open_frames) < 1:
            raise ValueError('число кадров должно быть не меньше 1')
        if not 0 <= self.open_pixels < self.closed_pixels:
            raise ValueError('нужно 0 <= open_pixels < closed_pixels')


def focal(width, cfg):
    return width / 2 / math.tan(cfg.camera_hfov / 2)


def ground_grid(shape, cfg, step=0.01, lateral_points=25):
    """Пиксели точек пола: дальности от камеры и (строки, столбцы, видимость) сетки."""
    height, width = shape[:2]
    f = focal(width, cfg)
    dist = np.arange(0.05, cfg.line_max_distance + 1e-9, step)
    lat = np.linspace(-cfg.line_half_width, cfg.line_half_width, lateral_points)
    d, la = np.meshgrid(dist, lat, indexing='ij')
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    depth = c * d + s * cfg.camera_height
    u = width / 2 + f * la / depth
    v = height / 2 + f * (c * cfg.camera_height - s * d) / depth
    cols, rows = np.floor(u).astype(int), np.floor(v).astype(int)
    seen = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
    return dist, np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1), seen


def white_mask(bgr, cfg):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return (hsv[..., 1] <= cfg.white_max_saturation) & (hsv[..., 2] >= cfg.white_min_value)


def stop_line_distance(image, cfg, grid=None):
    """Дальность от камеры до ближней кромки стоп-линии, м, или None."""
    dist, rows, cols, seen = grid if grid is not None else ground_grid(image.shape, cfg)
    white = white_mask(image[rows, cols], cfg) & seen
    # на дальностях, где сетка вне кадра, линии быть не может
    full = seen.all(axis=1)
    line = full & (white.mean(axis=1) >= cfg.line_min_fraction)
    step = dist[1] - dist[0]
    i = 0
    while i < len(line):
        if not line[i]:
            i += 1
            continue
        j = i
        while j < len(line) and line[j]:
            j += 1
        # слишком толстое белое пятно — не линия (линия 4 см)
        if (j - i) * step <= cfg.line_max_thickness + 1e-9:
            return float(dist[i])
        i = j
    return None


def red_mask(bgr, cfg):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0]
    hue = np.zeros(h.shape, bool)
    for lo, hi in zip(cfg.red_hue[::2], cfg.red_hue[1::2]):
        hue |= (h >= lo) & (h <= hi)
    return hue & (hsv[..., 1] >= cfg.red_min_saturation) & (hsv[..., 2] >= cfg.red_min_value)


def boom_pixels(image, cfg):
    """Красное опущенной стрелы (внизу перед роботом), поднятой (высоко) и нижняя строка."""
    height, width = image.shape[:2]
    f = focal(width, cfg)
    row = int(math.ceil(height / 2 + f * math.tan(cfg.boom_min_depression - cfg.camera_pitch)))
    row = min(max(row, 0), height)
    half = f * math.tan(cfg.boom_max_bearing)
    left, right = max(0, int(width / 2 - half)), min(width, int(width / 2 + half) + 1)
    high = int(height / 2 - f * math.tan(cfg.raised_min_elevation + cfg.camera_pitch))
    red = red_mask(image, cfg)
    low = red[row:, left:right]
    down = int(np.count_nonzero(low))
    up = int(np.count_nonzero(red[:max(high, 0)]))
    bottom = row + int(np.nonzero(low.any(axis=1))[0][-1]) if down else None
    return down, up, bottom


def boom_state(down, up, cfg):
    """Положение стрелы: 'closed', 'open' или None, если по кадру не понять."""
    if down >= cfg.closed_pixels:
        return CLOSED
    if down <= cfg.open_pixels and up >= cfg.raised_pixels:
        return OPEN
    return None


def boom_line_distance(bottom, height, width, cfg):
    """Дальность до стоп-линии по нижней строке красного опущенной стрелы."""
    f = focal(width, cfg)
    depression = cfg.camera_pitch + math.atan((bottom + 0.5 - height / 2) / f)
    if depression <= 0:
        return None
    return (cfg.camera_height - cfg.boom_bottom) / math.tan(depression) - cfg.line_to_boom


class GateStation(Station):
    """Подъезд к стоп-линии, ожидание подъёма стрелы, проезд под ней."""

    name = 'GATE'
    Config = GateConfig

    def __init__(self, cfg):
        self.cfg = cfg
        self.phase = None
        self.grid = None
        self.grid_shape = None
        self.stamp = None
        # путь по одометрии, на котором передний край дойдёт до ближней кромки линии
        self.line_path = None
        self.line_seen = False
        self.boom = None
        self.seen = 0
        self.opened = 0
        self.note = ''

    def measure(self, image):
        """(дальность до линии или None, состояние стрелы, дальность до линии по стреле)."""
        if self.grid_shape != image.shape[:2]:
            self.grid = ground_grid(image.shape, self.cfg)
            self.grid_shape = image.shape[:2]
        line = stop_line_distance(image, self.cfg, self.grid)
        down, up, bottom = boom_pixels(image, self.cfg)
        state = boom_state(down, up, self.cfg)
        by_boom = None
        if state == CLOSED and bottom is not None:
            by_boom = boom_line_distance(bottom, image.shape[0], image.shape[1], self.cfg)
        return line, state, by_boom

    def look(self, obs):
        """Обработать новый кадр, если он пришёл."""
        if obs.image is None or obs.image_stamp == self.stamp:
            return
        self.stamp = obs.image_stamp
        line, self.boom, by_boom = self.measure(obs.image)
        if line is not None:
            self.line_seen = True
        elif not self.line_seen:
            line = by_boom  # линии ещё не было: оценка по опущенной стреле
        near = line is not None and line <= self.cfg.start_distance
        self.seen = self.seen + 1 if near or self.boom == CLOSED else 0
        self.opened = self.opened + 1 if self.boom == OPEN else 0
        if line is not None and self.phase in (None, APPROACH):
            # кадр снят чуть раньше шага: поправка пути на задержку
            lag = 0.0 if obs.image_stamp is None else max(0.0, obs.now - obs.image_stamp)
            self.line_path = obs.path - lag * max(0.0, obs.speed) + line

    def should_start(self, obs):
        self.look(obs)
        return self.seen >= self.cfg.start_frames

    def lane(self, obs, speed):
        if obs.lane_linear <= 0.0:
            return 0.0, 0.0  # регулятор потерял полосу
        return min(obs.lane_linear, speed), obs.lane_angular

    def step(self, obs):
        self.look(obs)
        cfg = self.cfg
        if self.phase is None:
            self.phase = APPROACH
        if self.phase == APPROACH:
            if self.opened >= cfg.open_frames:
                self.phase = PASS
            elif self.line_path is not None and obs.path >= self.line_path - cfg.stop_gap:
                self.phase = WAIT
        elif self.phase == WAIT and self.opened >= cfg.open_frames:
            self.phase = PASS
        elif self.phase == PASS and self.boom == CLOSED:
            self.phase = WAIT  # стрелу опустили снова
        self.note = f'{self.phase}, стрела {self.boom}'
        if self.phase == APPROACH:
            return self.lane(obs, cfg.approach_speed)
        if self.phase == WAIT:
            return 0.0, 0.0
        if self.line_path is None:
            self.line_path = obs.path  # линию так и не увидели: отсчёт отсюда
        if obs.path >= self.line_path + cfg.pass_distance:
            return None
        return self.lane(obs, obs.lane_linear)
