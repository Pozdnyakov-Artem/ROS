"""Зона торможения по кадру: дальности до её ближнего и дальнего краёв на полу."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class BrakeConfig:
    # False — остановка только по одометрии (brake_distance)
    use_camera: bool = True
    # камера robocar: вынос от оси колёс, высота над полом, наклон вниз, угол обзора
    camera_x: float = 0.06
    camera_height: float = 0.103
    camera_pitch: float = 0.20
    camera_hfov: float = 2.0071286
    # зона — коричневая полоса поперёк дороги с жёлтыми полосами: «тёплые» тона HSV;
    # перед ней зелёная зона разгона, за ней асфальт — оба холодных тонов
    zone_lower: tuple = (8, 60, 30)
    zone_upper: tuple = (40, 255, 255)
    # блик на глянцевом полу высветляет зону: яркость не ниже glare_value, насыщенность
    # ниже, чем у зоны, тон прежний (или любой, если насыщенность меньше glare_gray).
    # Такие ряды продолжают зону, но сами зоной не считаются
    glare_value: int = 150
    glare_gray: int = 15
    # на настоящей трассе фон зоны бледный, а баланс белого камеры плавает: по тону и
    # насыщенности зону не отделить от блика на асфальте. warm_contrast > 0 — ряд относится
    # к зоне, если он «теплее» пола вокруг неё: ln(R / B) ряда больше, чем у пола в пределах
    # глубины зоны до и после него, не меньше чем на warm_contrast (от яркости и баланса
    # белого не зависит; пороги HSV и блик не используются). 0 — по порогам HSV
    warm_contrast: float = 0.0
    # шаг жёлтых полос поперёк зоны, м (на трассе 0.063): при warm_contrast > 0 в зоне должно
    # быть видно столько полос, сколько шагов помещается в её видимой части. 0 — не проверять
    stripe_step: float = 0.0
    # полоса пола перед роботом, в которой ищется зона: полуширина и дальности от камеры
    half_width: float = 0.10
    min_distance: float = 0.07
    max_distance: float = 1.0
    step: float = 0.01
    # ряд пола относится к зоне, если тёплых точек в нём не меньше этой доли
    row_fraction: float = 0.5
    # глубина зоны по регламенту; если видны оба края, расстояние между ними должно
    # отличаться от неё не больше чем на depth_tolerance
    zone_depth: float = 0.36
    depth_tolerance: float = 0.08
    # полосы тёплых и высветленных рядов в пределах глубины зоны считаются одной зоной,
    # если таких рядов в ней не меньше доли min_fill, а тёплых — не меньше min_core, м;
    # зона, у которой виден только один край, должна быть не короче min_band
    min_fill: float = 0.6
    min_core: float = 0.04
    min_band: float = 0.08
    # край дальше max_edge_distance не используется: там пиксель — несколько сантиметров
    max_edge_distance: float = 0.7
    # кадр ищется, когда по одометрии до середины зоны осталось меньше search_distance, а
    # найденная точка остановки может отличаться от одометрии не больше чем на max_correction
    search_distance: float = 1.2
    max_correction: float = 0.45
    # точка остановки — медиана по последним оценкам
    median_frames: int = 3
    # запаздывание кадра учитывается не больше max_lag секунд
    max_lag: float = 0.3

    def validate(self):
        positive = (self.camera_height, self.camera_hfov, self.half_width, self.min_distance,
                    self.step, self.min_band, self.zone_depth, self.depth_tolerance,
                    self.max_edge_distance, self.search_distance, self.max_correction)
        if not all(math.isfinite(v) and v > 0 for v in positive):
            raise ValueError('геометрия зоны торможения должна быть положительной')
        if not self.min_distance + self.min_band < self.max_distance:
            raise ValueError('нужно min_distance + min_band < max_distance')
        if not 0 < self.row_fraction <= 1:
            raise ValueError('row_fraction вне (0, 1]')
        if len(self.zone_lower) != 3 or len(self.zone_upper) != 3:
            raise ValueError('zone_lower и zone_upper — тройки HSV')
        if not 0 < self.min_fill <= 1:
            raise ValueError('min_fill вне (0, 1]')
        if self.median_frames < 1 or self.max_lag < 0 or self.min_core < 0:
            raise ValueError('median_frames >= 1, max_lag и min_core >= 0')
        if not (math.isfinite(self.warm_contrast) and self.warm_contrast >= 0
                and math.isfinite(self.stripe_step) and self.stripe_step >= 0):
            raise ValueError('warm_contrast и stripe_step >= 0')


def ground_grid(shape, cfg, lateral_points=21):
    """Пиксели точек пола: дальности от камеры и (строки, столбцы, видимость) сетки."""
    height, width = shape[:2]
    f = width / 2 / math.tan(cfg.camera_hfov / 2)
    dist = np.arange(cfg.min_distance, cfg.max_distance + 1e-9, cfg.step)
    lat = np.linspace(-cfg.half_width, cfg.half_width, lateral_points)
    d, la = np.meshgrid(dist, lat, indexing='ij')
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    depth = c * d + s * cfg.camera_height
    u = width / 2 + f * la / depth
    v = height / 2 + f * (c * cfg.camera_height - s * d) / depth
    cols, rows = np.floor(u).astype(int), np.floor(v).astype(int)
    seen = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
    return dist, np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1), seen


def warm_rows(image, cfg, grid):
    """Ряды пола теплее пола вокруг: ln(R / B) выше, чем до и после, на warm_contrast."""
    dist, rows, cols, seen = grid
    pixels = image[rows, cols].astype(np.float32)
    warmth = np.log((pixels[..., 2] + 1.0) / (pixels[..., 0] + 1.0))
    # ряд тёплый, если тёплых точек в нём не меньше row_fraction
    warmth = np.quantile(warmth, 1.0 - cfg.row_fraction, axis=1)
    full = seen.all(axis=1)
    cold = float(warmth[full].min()) if full.any() else 0.0
    # пол без зоны: профиль без «горбов» уже окна (окно шире зоны). Перед сеткой пол
    # считается холодным (зона может начинаться под камерой), за сеткой — как в её конце:
    # плавное потепление пола с дальностью (блик) горбом не считается
    half = int(round((cfg.zone_depth + cfg.depth_tolerance) / cfg.step)) // 2 + 3
    window = 2 * half + 1
    padded = np.r_[np.full(2 * half, -np.inf), np.where(full, warmth, -np.inf),
                   np.full(2 * half, warmth[-1] if full[-1] else -np.inf)]
    lowest = np.lib.stride_tricks.sliding_window_view(padded, window).min(axis=1)
    floor = np.lib.stride_tricks.sliding_window_view(lowest, window).max(axis=1)
    core = full & (warmth - np.maximum(floor, cold) >= cfg.warm_contrast)
    edges = np.flatnonzero(np.diff(np.r_[False, core, False].astype(np.int8)))
    for i, j in zip(edges[::2], edges[1::2]):
        if not zone_like(warmth[i:j], cfg):
            core[i:j] = False
    return core, core, dist


def zone_like(warmth, cfg):
    """Тёплая полоса похожа на зону: фон ровный по глубине, на нём жёлтые полосы."""
    # фон — нижняя четверть значений (жёлтые полосы теплее него): в ближней и дальней
    # половинах он отличается меньше чем на половину warm_contrast. Пол, который плавно
    # холодеет от камеры вдаль (блик у самого робота), ровным не будет
    half = max(1, len(warmth) // 2)
    if abs(np.quantile(warmth[:half], 0.25) - np.quantile(warmth[-half:], 0.25)) \
            > cfg.warm_contrast / 2:
        return False
    if cfg.stripe_step <= 0:
        return True
    # жёлтые полосы теплее фона на половину warm_contrast; на глубине полосы их должно
    # поместиться столько, сколько шагов (одна может попасть на край). Пятно блика на
    # холодном полу тёплое, но без полос
    stripes = warmth >= np.quantile(warmth, 0.25) + cfg.warm_contrast / 2
    count = np.count_nonzero(np.diff(np.r_[False, stripes].astype(np.int8)) > 0)
    return count >= max(1, int(len(warmth) * cfg.step / cfg.stripe_step) - 1)


def zone_rows(image, cfg, grid=None):
    """Для каждой дальности сетки: ряд пола в зоне, ряд в зоне или под бликом; дальности."""
    grid = grid if grid is not None else ground_grid(image.shape, cfg)
    if cfg.warm_contrast > 0:
        return warm_rows(image, cfg, grid)
    dist, rows, cols, seen = grid
    hsv = cv2.cvtColor(np.ascontiguousarray(image[rows, cols]), cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    hue = (h >= cfg.zone_lower[0]) & (h <= cfg.zone_upper[0])
    warm = cv2.inRange(hsv, np.array(cfg.zone_lower, np.uint8),
                       np.array(cfg.zone_upper, np.uint8)) > 0
    glare = (v >= cfg.glare_value) & (s < cfg.zone_lower[1]) & (hue | (s < cfg.glare_gray))
    full = seen.all(axis=1)
    core = full & (warm.mean(axis=1) >= cfg.row_fraction)
    maybe = full & ((warm | glare).mean(axis=1) >= cfg.row_fraction)
    return core, maybe, dist


def zone_edges(image, cfg, grid=None):
    """Дальности от камеры до ближнего и дальнего краёв зоны, м; None — край не виден."""
    core, maybe, dist = zone_rows(image, cfg, grid)
    n = len(maybe)
    # начала и концы полос
    edges = np.flatnonzero(np.diff(np.r_[False, maybe, False].astype(np.int8)))
    starts, ends = edges[::2], edges[1::2]
    reach = int(round((cfg.zone_depth + cfg.depth_tolerance) / cfg.step))
    for i in starts:
        # зона начинается с этой полосы и занимает все полосы в пределах своей глубины
        j = int(ends[starts <= i + reach].max())
        length = (j - i) * cfg.step
        if maybe[i:j].mean() < cfg.min_fill or core[i:j].sum() * cfg.step < cfg.min_core:
            continue
        # край на границе сетки не виден: зона продолжается под камерой или вдали
        near = float(dist[i]) if i > 0 else None
        far = float(dist[j]) if j < n else None
        if near is not None and far is not None:
            if abs(length - cfg.zone_depth) <= cfg.depth_tolerance:
                return near, far
        elif length >= cfg.min_band and length <= cfg.zone_depth + cfg.depth_tolerance:
            return near, far
    return None, None


def rest_to_center(near, far, cfg):
    """Сколько оси колёс ехать до середины зоны по ближайшему видимому краю, м, или None."""
    if near is not None and near <= cfg.max_edge_distance:
        return near + cfg.camera_x + cfg.zone_depth / 2
    if far is not None and far <= cfg.max_edge_distance:
        return far + cfg.camera_x - cfg.zone_depth / 2
    return None
