"""Detect a plausible pair of painted boundaries in multiple ground arcs."""

from dataclasses import dataclass
from functools import lru_cache

import cv2
import numpy as np

# вид сверху для masks='contrast': клетка пола, ближняя граница и полуширина, м
CELL = 0.005
VIEW_NEAR = 0.08
VIEW_HALF = 1.2
# ближнее звено цепочки по одной ленте лежит сбоку: не ближе этого угла к курсу, рад
SIDE_MIN = 0.1


@dataclass(frozen=True)
class DetectorConfig:
    roi_top: float = 0.38
    roi_bottom: float = 0.94
    target_x: float = 0.5
    yellow_left: bool = True
    yellow_lower: tuple = (15, 90, 100)
    yellow_upper: tuple = (42, 255, 255)
    white_lower: tuple = (0, 0, 228)
    white_upper: tuple = (179, 62, 255)
    camera_height: float = 0.14
    camera_pitch: float = 0.20
    camera_hfov: float = 1.51843645
    near_radius: float = 0.24
    far_radius: float = 0.85
    target_radius: float = 0.46
    min_width_m: float = 0.18
    max_width_m: float = 0.49
    lane_width_m: float = 0.31
    # если пары границ нет, вести по одной линии со сдвигом на половину полосы
    single_line: bool = False
    scan_count: int = 28
    min_pairs: int = 4
    # если пара границ видна только дальше цели, вести по ленте, которая ближе к роботу
    prefer_near: bool = False
    # на сколько радиан цель может сдвинуться от прошлого кадра (hint); больше — полосы нет
    hint_jump: float = 0.5
    # цепочка, начатая с кромки ленты, годится, если её цель не дальше hint_keep от прошлой
    hint_keep: float = 0.15
    # как искать ленты: 'hsv' — пороги yellow_*/white_* по всему кадру; 'contrast' — узкие
    # полосы шириной с ленту, которые светлее (белая) или желтее (жёлтая) своего окружения
    # на виде сверху; яркость кадра и широкие блики на результат не влияют. Из порогов hsv
    # в этом режиме работает только оттенок жёлтого (H из yellow_lower и yellow_upper)
    masks: str = 'hsv'
    tape_width_m: float = 0.03
    # полоса шире ridge_scale * tape_width_m — пятно (блик, остров, зона), а не лента;
    # уже thin_scale * tape_width_m — складка или шум
    ridge_scale: float = 2.2
    thin_scale: float = 0.5
    # полоса короче long_scale * tape_width_m цепочку не начинает (угол пятна, шум)
    long_scale: float = 1.5
    # лента ярче окружения (белая, V) или желтее его (жёлтая, min(R, G) - B) не меньше чем на
    # *_contrast уровней и не меньше чем на долю *_relative от собственной яркости
    white_contrast: float = 25.0
    white_relative: float = 0.20
    yellow_contrast: float = 20.0
    yellow_relative: float = 0.15
    # отношение контраста по жёлтому к контрасту по яркости: у белой ленты не больше
    # white_max_yellow, у жёлтой не меньше yellow_min_yellow, между ними — не лента
    white_max_yellow: float = 0.35
    yellow_min_yellow: float = 0.50
    # Белая лента на синеватом асфальте: контраст по (R - B) не меньше этой доли контраста
    # по яркости. У блика на асфальте его нет. 0 — не проверять (асфальт серый)
    white_tint: float = 0.0
    # баланс белого для masks: contrast: синий канал умножается на blue_gain. На трассе свет из
    # окон синеватый, белая краска выходит с R/B 0.85..0.92, жёлтая — всего 0.98..1.4
    blue_gain: float = 1.0
    # одиночная левая (жёлтая) лента считается границей, если на ближней дуге она не правее
    # left_beside радиан от курса. -0.1 — только слева; больше 0 — и прямо перед роботом:
    # робот довернул к внутренней границе шпильки, и от неё надо уходить вправо
    left_beside: float = -0.1

    def validate(self):
        if not (0 <= self.roi_top < self.roi_bottom <= 1
                and self.roi_bottom - self.roi_top >= 0.05):
            raise ValueError('ROI must span at least 0.05 of image height')
        if not 0 < self.target_x < 1:
            raise ValueError('target_x must be within the image')
        if not (0.02 < self.camera_height < 1 and 0 <= self.camera_pitch <= 0.8
                and 0.2 < self.camera_hfov < 2.6):
            raise ValueError('invalid camera calibration')
        if not 0.10 < self.near_radius < self.target_radius < self.far_radius <= 2:
            raise ValueError('invalid ground scan radii')
        if not 0 < self.min_width_m <= self.lane_width_m <= self.max_width_m <= 2:
            raise ValueError('invalid lane width interval')
        if not 3 <= self.min_pairs <= self.scan_count <= 40:
            raise ValueError('require 3 <= min_pairs <= scan_count <= 40')
        if not 0 <= self.hint_keep <= self.hint_jump <= 2 or self.hint_jump < 0.05:
            raise ValueError('require 0 <= hint_keep <= hint_jump, 0.05 <= hint_jump <= 2 rad')
        if self.masks not in ('hsv', 'contrast'):
            raise ValueError("masks must be 'hsv' or 'contrast'")
        if not (0.005 <= self.tape_width_m <= 0.2 and 1.2 <= self.ridge_scale <= 6
                and 0 <= self.thin_scale < 1 <= self.long_scale <= 20):
            raise ValueError('invalid tape width or ridge scales')
        if not (0 < self.white_contrast <= 255 and 0 < self.yellow_contrast <= 255
                and 0 <= self.white_relative < 1 and 0 <= self.yellow_relative < 1
                and 0 <= self.white_max_yellow <= self.yellow_min_yellow <= 10
                and 0 <= self.white_tint <= 1 and 0.3 <= self.blue_gain <= 2
                and -0.5 <= self.left_beside <= 0.8):
            raise ValueError('invalid tape contrast thresholds')
        for low, high in ((self.yellow_lower, self.yellow_upper),
                          (self.white_lower, self.white_upper)):
            if len(low) != 3 or len(high) != 3 or not all(
                0 <= lo <= hi <= limit for lo, hi, limit in zip(low, high, (179, 255, 255))
            ):
                raise ValueError('HSV bounds must be ordered H=0..179, S,V=0..255')


@dataclass
class Detection:
    error: float | None
    center: tuple | None
    pairs: list
    yellow: np.ndarray
    white: np.ndarray
    roi: tuple
    # направление на центр полосы в конце просмотра, рад (влево +); None — полосы нет
    ahead: float | None = None
    # 'pair' — обе границы, 'right'/'left' — ведём по одной линии
    mode: str | None = None
    # направление на цель от камеры, рад (вправо +); подсказка hint для следующего кадра
    angle: float | None = None


def projection(width, height, radius, angle, cfg):
    """Project ground points relative to the RGB camera into pixel coordinates."""
    f = width / (2.0 * np.tan(cfg.camera_hfov / 2.0))
    forward = radius * np.cos(angle)
    lateral = radius * np.sin(angle)
    c, s = np.cos(cfg.camera_pitch), np.sin(cfg.camera_pitch)
    depth = c * forward + s * cfg.camera_height
    vertical = c * cfg.camera_height - s * forward
    return ((width - 1) / 2 + f * lateral / depth,
            (height - 1) / 2 + f * vertical / depth)


@lru_cache(maxsize=4)
def top_view(width, height, top, bottom, cfg):
    """Карты вида сверху: клетка пола -> пиксель кадра и пиксель ROI -> клетка."""
    f = width / (2.0 * np.tan(cfg.camera_hfov / 2.0))
    c, s = np.cos(cfg.camera_pitch), np.sin(cfg.camera_pitch)
    cx, cy, h = (width - 1) / 2, (height - 1) / 2, cfg.camera_height
    forward = np.arange(VIEW_NEAR, cfg.far_radius + 0.10, CELL)
    lateral = np.arange(-VIEW_HALF, VIEW_HALF, CELL)
    depth = c * forward + s * h
    map_x = (cx + f * lateral[None, :] / depth[:, None]).astype(np.float32)
    map_y = np.repeat((cy + f * (c * h - s * forward) / depth)[:, None], lateral.size, axis=1)
    # обратно: строка кадра -> расстояние вперёд по полу, столбец -> в сторону
    k = (np.arange(top, bottom) - cy) / f
    below = k * c + s > 1e-6
    ahead = np.where(below, h * (c - k * s) / np.where(below, k * c + s, 1.0), -1.0)
    side = (np.arange(width) - cx)[None, :] / f * (c * ahead + s * h)[:, None]
    i = np.rint((ahead - forward[0]) / CELL).astype(int)[:, None]
    j = np.rint((side + VIEW_HALF) / CELL).astype(int)
    inside = below[:, None] & (0 <= i) & (i < forward.size) & (0 <= j) & (j < lateral.size)
    index = np.where(inside, i * lateral.size + j, 0)
    return map_x, map_y.astype(np.float32), index, inside


def local(channel, cfg):
    """Контраст клетки с окружением: (полоса уже ridge_scale лент, кромка у тёмного)."""
    # Ядро шириной ridge_scale лент. Размыкание (эрозия + дилатация) стирает всё, что уже
    # ядра: разность с исходным — узкие полосы. Разность с одной эрозией — насколько клетка
    # ярче самого тёмного места в радиусе ленты.
    size = int(round(cfg.ridge_scale * cfg.tape_width_m / CELL)) | 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    dark = cv2.erode(channel, kernel)
    return cv2.subtract(channel, cv2.dilate(dark, kernel)), cv2.subtract(channel, dark)


def contrast_masks(image, cfg, top, bottom):
    """Маски жёлтой и белой ленты в ROI по локальному контрасту на виде сверху."""
    # Маски двух уровней. 255 — узкая длинная полоса: лента видна целиком. 128 — короткий
    # обрывок такой полосы или, для белой ленты, только светлая кромка у тёмного асфальта:
    # вдали тонкая тёмная обводка между белой лентой и светлым полем не видна, лента
    # сливается с полем, и от неё остаётся одна кромка. Такая же кромка есть у блика, поэтому
    # с уровня 128 цепочка не начинается, а только продолжается.
    height, width = image.shape[:2]
    map_x, map_y, index, inside = top_view(width, height, top, bottom, cfg)
    # шум сглаживается в кадре, а не на виде сверху: пиксель вдали накрывает несколько клеток,
    # и там размытие стёрло бы обводку раньше
    smooth = cv2.GaussianBlur(image, (3, 3), 0.8)
    # за краем кадра повторяется крайний пиксель: светлое поле у края остаётся широким
    view = cv2.remap(smooth, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    if cfg.blue_gain != 1.0:
        view[..., 0] = cv2.convertScaleAbs(view[..., 0], alpha=cfg.blue_gain)
    blue, green, red = cv2.split(view)
    value = cv2.max(cv2.max(blue, green), red)
    # «жёлтое» не меняется, когда блик добавляет ко всем каналам поровну
    warm = cv2.subtract(cv2.min(green, red), blue)
    bright, rise = local(value, cfg)
    golden, tint = local(warm, cfg)
    # Блик на синеватом асфальте быстрее всего насыщает синий канал, и по V лента в нём
    # пропадает раньше, чем по самому тёмному каналу; берётся больший из двух контрастов.
    pale = local(cv2.min(cv2.min(blue, green), red), cfg)
    bright, rise = cv2.max(bright, pale[0]), cv2.max(rise, pale[1])
    # оттенок отсекает красное и зелёное: полосы на стреле шлагбаума, короб парковки
    hue = cv2.cvtColor(view, cv2.COLOR_BGR2HSV)[..., 0]
    # цвет ленты — отношение двух её контрастов (по жёлтому и по яркости): блик срезает оба
    # одинаково, поэтому отношение не меняется, пока лента вообще видна
    yellow = (golden >= cfg.yellow_contrast) & (golden >= cfg.yellow_relative * value) \
        & (golden >= cfg.yellow_min_yellow * bright) \
        & (hue >= cfg.yellow_lower[0]) & (hue <= cfg.yellow_upper[0])
    white = (bright >= cfg.white_contrast) & (bright >= cfg.white_relative * value) \
        & (golden <= cfg.white_max_yellow * bright)
    if cfg.white_tint > 0:
        # Блик на асфальте — это цвет асфальта плюс свет: он остаётся таким же синеватым,
        # как асфальт вокруг. Белая краска синевы не имеет: полоса ленты «теплее» асфальта.
        offset = np.full_like(red, 128)
        tone = cv2.add(cv2.subtract(red, blue), offset)
        tone = cv2.subtract(tone, cv2.subtract(blue, red))
        white &= local(tone, cfg)[0] >= cfg.white_tint * bright
    # кромка: клетка ярче самого тёмного места в радиусе ленты
    edge = (rise >= cfg.white_contrast) & (rise >= cfg.white_relative * value) \
        & (tint <= cfg.white_max_yellow * rise)
    thin = int(round(cfg.thin_scale * cfg.tape_width_m / CELL))
    long = int(round(cfg.long_scale * cfg.tape_width_m / CELL))
    levels = []
    for sure, weak in ((yellow, yellow), (white, white | edge)):
        sure, weak = sure.astype(np.uint8), weak.astype(np.uint8)
        if thin >= 2:
            kernel = np.ones((thin, thin), np.uint8)
            sure = cv2.morphologyEx(sure, cv2.MORPH_OPEN, kernel)
            weak = cv2.morphologyEx(weak, cv2.MORPH_OPEN, kernel)
        # лента длинная; короткий обрывок (угол пятна, шум) цепочку не начинает
        _, labels, stats, _ = cv2.connectedComponentsWithStats(sure, connectivity=8)
        size = np.maximum(stats[:, cv2.CC_STAT_WIDTH], stats[:, cv2.CC_STAT_HEIGHT])
        size[0] = 0
        level = np.where((size >= long)[labels], 255, np.maximum(sure, weak) * 128)
        levels.append(np.where(inside, level.astype(np.uint8).ravel()[index], 0))
    return levels


def spans(mask, x, y, visible, angles, firm=None):
    """Find compact intersections between a ground arc and a mask."""
    # firm — множество, куда попадают пересечения с уровнем маски 255 (лента видна целиком)
    level = np.zeros(angles.size, dtype=np.uint8)
    level[visible] = mask[y[visible], x[visible]]
    edges = np.flatnonzero(np.diff(np.r_[False, level > 0, False]))
    found = []
    for lo, hi in zip(edges[::2], edges[1::2]):
        if 2 <= hi - lo and angles[hi - 1] - angles[lo] < 0.40:
            found.append((lo + hi - 1) // 2)
            if firm is not None and level[lo:hi].max() == 255:
                firm.add(found[-1])
    return found


def candidates(arc, angles, cfg, side):
    """Варианты центра на одной дуге: (центр, левый индекс, правый индекс, штраф, уверенный)."""
    radius, _, _, ls, rs, _, firm = arc
    if side is None:
        found = []
        for l in ls:
            for r in rs:
                if l >= r:
                    continue
                gap = 2 * radius * np.sin((angles[r] - angles[l]) / 2)
                if cfg.min_width_m <= gap <= cfg.max_width_m:
                    found.append(((angles[l] + angles[r]) / 2, l, r,
                                  abs(gap - cfg.lane_width_m), l in firm[0] and r in firm[1]))
        return found
    half = cfg.lane_width_m / 2
    if radius <= half:
        return []
    shift = np.arcsin(half / radius)
    if side == 'right':
        return [(angles[r] - shift, r, r, 0.0, r in firm[1]) for r in rs]
    return [(angles[l] + shift, l, l, 0.0, l in firm[0]) for l in ls]


def step(arc, options, anchor, unsure=False):
    """Лучшее продолжение цепочки на дуге: звено (радиус, центр, точки) или None."""
    # anchor None — начало цепочки: ближе к оси робота и только с уверенного пересечения,
    # если не разрешено иное (unsure)
    choices = []
    for center, l, r, penalty, sure in options:
        jump = abs(center - (anchor or 0.0))
        if (sure or unsure) if anchor is None else jump <= 0.28:
            # кромка без видимой ленты годится, только если самой ленты рядом нет
            choices.append((not sure, jump + penalty, l, r, center))
    if not choices:
        return None
    _, _, l, r, center = min(choices)
    radius, x, y = arc[:3]
    return radius, center, (int(x[l]), int(y[l]), int(x[r]), int(y[r])), (l, r)


def aim(trace, cfg):
    """Радиус и направление цели на цепочке (радиус, центр, точки)."""
    radii, centers, _ = zip(*trace)
    requested = min(max(cfg.target_radius, radii[0]), radii[-1] + 0.08)
    angle = np.interp(requested, radii, centers)
    if requested > radii[-1] and len(radii) >= 2:
        # Use the last supported arc slope, for at most 8 cm beyond observed paint.
        slope = np.polyfit(radii[-4:], centers[-4:], 1)[0]
        angle += np.clip(slope * (requested - radii[-1]), -0.24, 0.24)
    return requested, float(np.clip(angle, -0.65, 0.65))


def follow(arcs, angles, cfg):
    """Пара границ: самая длинная непрерывная цепочка центров от ближней дуги к дальней."""
    groups = []
    trace = []
    for arc in arcs:
        # одна цепочка от ближней дуги, после разрыва начинается новая
        connected = trace and arc[0] - trace[-1][0] <= 0.08
        link = step(arc, candidates(arc, angles, cfg, None), trace[-1][1] if connected else None)
        if link is None:
            continue
        if not connected:
            trace = []
            groups.append(trace)
        trace.append(link[:3])
    return max(groups, key=len, default=[])


def chains(arcs, angles, cfg, side, unsure=False):
    """Одна лента: цепочки вдоль правой или левой границы, (цепочка, начата уверенно)."""
    # Цепочка начинается с каждого ещё не занятого пересечения, иначе короткое пятно рядом
    # с роботом (стрелка, складка, блик) перехватывает цепочку у ленты. Сначала строятся
    # цепочки от уверенных пересечений, потом (unsure) — от оставшихся неуверенных.
    options = [candidates(arc, angles, cfg, side) for arc in arcs]
    groups = []
    taken = set()
    for sure in (True, False) if unsure else (True,):
        for first, arc in enumerate(arcs):
            for option in sorted(options[first], key=lambda o: abs(o[0])):
                if option[4] != sure or (first,) + option[1:3] in taken:
                    continue
                link = step(arc, [option], None, unsure)
                trace = [link[:3]]
                taken.add((first,) + link[3])
                for i in range(first + 1, len(arcs)):
                    if arcs[i][0] - trace[-1][0] > 0.08:
                        break
                    link = step(arcs[i], options[i], trace[-1][1])
                    if link is not None:
                        trace.append(link[:3])
                        taken.add((i,) + link[3])
                groups.append((trace, sure))
    return groups


def beside(trace, side, cfg):
    """Цепочка начинается рядом с роботом: правая граница справа от курса, левая — слева."""
    # Полоса поперёк дороги впереди — это не граница рядом с роботом, а блик или дальний
    # участок ленты на повороте: по одному ему нельзя понять, когда поворачивать.
    radius, center, _ = trace[0]
    if radius > cfg.target_radius + 0.08:
        return False
    shift = np.arcsin(cfg.lane_width_m / 2 / radius)
    return center + shift >= SIDE_MIN if side == 'right' else center - shift <= cfg.left_beside


def single(arcs, angles, cfg, hint):
    """Ведение по одной ленте: (цепочка, 'right' или 'left')."""
    # сначала правая граница (внешняя на левых поворотах), затем левая
    found = [(trace, side, sure) for side in ('right', 'left')
             for trace, sure in chains(arcs, angles, cfg, side, hint is not None)]
    # Граница должна быть видна рядом с роботом. Если она там есть, годятся и другие
    # цепочки с той же стороны: на крутом повороте лента уходит поперёк курса, и её
    # дальний участок не связать в одну цепочку с ближним.
    anchored = {side for trace, side, sure in found
                if sure and len(trace) >= 2 and beside(trace, side, cfg)}
    found = [t for t in found if t[1] in anchored or beside(t[0], t[1], cfg)]
    firm = [t for t in found if t[2]]
    best = max(firm, key=lambda t: len(t[0]), default=([], 'right'))
    if hint is None:
        return best[:2]

    def off(item):
        return abs(aim(item[0], cfg)[1] - hint)

    if len(best[0]) >= cfg.min_pairs and off(best) <= cfg.hint_jump:
        return best[:2]
    # Уверенной цепочки нет или она ведёт далеко в сторону от прошлого кадра. Лента под
    # бликом видна только кромкой, и начать цепочку уверенно не с чего: годится и начатая
    # с кромки, если она ведёт туда, где полоса была в прошлом кадре.
    kept = [t for t in found if not t[2] and len(t[0]) >= cfg.min_pairs
            and off(t) <= cfg.hint_keep]
    return max(kept, key=lambda t: len(t[0]), default=best)[:2]


def side_lines(mask, top, bottom, right):
    """Маска пятен, доходящих до левого (right=False) или правого края кадра."""
    # Лента границы рядом с роботом уходит за боковой край кадра; стрелки и штрихи
    # внутри полосы до него не достают.
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask[top:bottom], connectivity=8)
    x0 = stats[:, cv2.CC_STAT_LEFT]
    keep = x0 + stats[:, cv2.CC_STAT_WIDTH] == mask.shape[1] if right else x0 == 0
    keep[0] = False
    lines = np.zeros_like(mask)
    lines[top:bottom] = keep[labels] * 255
    return lines


def scan(left, right, x, y, visible, angles, radius):
    """Дуга с пересечениями обеих масок: уверенные — там, где маска равна 255."""
    firm = (set(), set())
    return (radius, x, y, spans(left, x, y, visible, angles, firm[0]),
            spans(right, x, y, visible, angles, firm[1]), visible, firm)


def near_line(arcs, angles, cfg, left, right, top, bottom, limit, hint):
    """Цепочка по одной ленте на дугах ближе limit: (trace, mode) или None."""
    # кромка без ленты (уровень 128) здесь не считается: рядом с роботом лента видна целиком
    left = side_lines((left == 255).astype(np.uint8), top, bottom, False)
    right = side_lines((right == 255).astype(np.uint8), top, bottom, True)
    near = [scan(left, right, arc[1], arc[2], arc[5], angles, arc[0])
            for arc in arcs if arc[0] < limit]
    trace, mode = single(near, angles, cfg, hint)
    return (trace, mode) if len(trace) >= cfg.min_pairs else None


def detect(image, cfg, hint=None):
    """Pair edges on arcs in the ground plane and project the target back to the image."""
    # hint — направление цели прошлого кадра (Detection.angle): скачок цели от него считается
    # потерей полосы, а лента, видная только кромкой, принимается рядом с ним
    height, width = image.shape[:2]
    top, bottom = int(cfg.roi_top * height), int(cfg.roi_bottom * height)
    yellow = np.zeros((height, width), np.uint8)
    white = np.zeros_like(yellow)
    if bottom - top < 5 or width < 16:
        return Detection(None, None, [], yellow, white, (top, bottom))
    if cfg.masks == 'contrast':
        yellow[top:bottom], white[top:bottom] = contrast_masks(image, cfg, top, bottom)
    else:
        hsv = cv2.cvtColor(image[top:bottom], cv2.COLOR_BGR2HSV)
        yellow[top:bottom] = cv2.inRange(hsv, cfg.yellow_lower, cfg.yellow_upper)
        white[top:bottom] = cv2.inRange(hsv, cfg.white_lower, cfg.white_upper)
    left, right = (yellow, white) if cfg.yellow_left else (white, yellow)
    angles = np.linspace(-1.12, 1.12, 481)
    arcs = []
    for radius in np.linspace(cfg.near_radius, cfg.far_radius, cfg.scan_count):
        px, py = projection(width, height, radius, angles, cfg)
        x, y = np.rint(px).astype(int), np.rint(py).astype(int)
        visible = (0 <= x) & (x < width) & (top <= y) & (y < bottom)
        arcs.append(scan(left, right, x, y, visible, angles, radius))
    trace, mode = follow(arcs, angles, cfg), 'pair'
    if len(trace) < cfg.min_pairs and cfg.single_line:
        trace, mode = single(arcs, angles, cfg, hint)
    elif cfg.prefer_near and cfg.single_line and trace[0][0] > cfg.target_radius:
        # пара видна только вдалеке: до неё ещё надо доехать вдоль ближней ленты
        near = near_line(arcs, angles, cfg, left, right, top, bottom, trace[0][0], hint)
        if near is not None:
            trace, mode = near
    pairs = [entry[2] for entry in trace]
    if len(pairs) < cfg.min_pairs:
        return Detection(None, None, pairs, yellow, white, (top, bottom))

    requested, angle = aim(trace, cfg)
    if hint is not None and abs(angle - hint) > cfg.hint_jump:
        # цель не может уйти так далеко за один кадр: это не полоса, а блик или чужая лента
        return Detection(None, None, pairs, yellow, white, (top, bottom))
    x, y = projection(width, height, requested, angle, cfg)
    target = cfg.target_x * (width - 1)
    return Detection(float((target - x) / (width / 2)), (float(x), int(y)), pairs,
                     yellow, white, (top, bottom), ahead=-float(trace[-1][1]), mode=mode,
                     angle=angle)


def debug_panel(image, result, config, status):
    """Show the raw image, the tracked lane, and both masks at half size."""
    view = image.copy()
    height, width = view.shape[:2]
    for y in result.roi:
        cv2.line(view, (0, y), (width - 1, y), (220, 170, 0), 2)
    left_color, right_color = ((0, 215, 255), (255, 255, 255))
    if not config.yellow_left:
        left_color, right_color = right_color, left_color
    for lx, ly, rx, ry in result.pairs:
        cv2.circle(view, (lx, ly), 6, left_color, -1)
        cv2.circle(view, (rx, ry), 6, right_color, -1)
    if result.center is not None:
        x, y = result.center
        target = round(config.target_x * (width - 1))
        cv2.circle(view, (round(x), y), 9, (0, 255, 0), -1)
        cv2.drawMarker(view, (target, y), (255, 140, 0), cv2.MARKER_CROSS, 28, 3)
    panels = [(image.copy(), 'Raw camera'), (view, status),
              (cv2.cvtColor(result.yellow, cv2.COLOR_GRAY2BGR), 'Yellow mask'),
              (cv2.cvtColor(result.white, cv2.COLOR_GRAY2BGR), 'White mask')]
    tiles = []
    for tile, title in panels:
        cv2.rectangle(tile, (0, 0), (width - 1, 37), (25, 25, 25), -1)
        cv2.putText(tile, title, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.75,
                    (255, 255, 255), 2, cv2.LINE_AA)
        tiles.append(cv2.resize(tile, (max(1, width // 2), max(1, height // 2))))
    return np.vstack((np.hstack(tiles[:2]), np.hstack(tiles[2:])))
