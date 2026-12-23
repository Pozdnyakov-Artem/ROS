"""Шлагбаум: стоп-линия и положение стрелы по кадру, остановка перед линией и проезд."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from robocar_mission.mission import Station

SEEK = 'seek'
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
    # белая разметка: почти без цвета и ярче асфальта перед роботом (нижний квартиль яркости
    # точек пола) на white_contrast, но не темнее white_min_value: порог следует за светом
    white_min_value: int = 90
    white_max_saturation: int = 60
    white_contrast: int = 50
    # стоп-линия: на одной прямой поперёк курса (наклон до line_max_angle рад) белое закрывает
    # почти всю полосу шириной 2 * line_half_width, толщина как у линии разметки
    # (надпись «СТОП», продольные ленты, пятна и волны бликов так не выглядят)
    line_half_width: float = 0.12
    line_min_fraction: float = 0.7
    line_min_thickness: float = 0.015
    line_max_thickness: float = 0.10
    line_max_distance: float = 0.95
    line_max_angle: float = 0.2
    line_angle_step: float = 0.05
    # кромки резкие: пол в line_margin м до и после линии темнее её на edge_contrast, а
    # перепад между соседними строками кадра у обеих кромок — не меньше edge_sharpness этой
    # разницы (у пятна блика или размытого отражения окна яркость спадает плавно)
    line_margin: tuple = (0.02, 0.06)
    edge_contrast: int = 40
    edge_sharpness: float = 0.25
    # линия принята, когда confirm_frames кадров показали её в одном месте трассы (путь
    # плюс дальность, разброс до confirm_tolerance), робот за них проехал confirm_travel и
    # линия нашлась хотя бы в confirm_share кадров, где была в поле зрения: блик от окна
    # или лампы едет вместе с роботом, а два разных блика в одном месте — случайность
    confirm_frames: int = 3
    confirm_tolerance: float = 0.04
    confirm_travel: float = 0.08
    confirm_share: float = 0.6
    # стоп-линия стоит на прямой: пока её подтверждаем, курс меняется не больше чем на
    # confirm_max_turn рад (в повороте поперёк курса ложатся ленты, полосы бликов и складки)
    confirm_max_turn: float = 0.12
    # красные полосы и флажок стрелы
    red_hue: tuple = (0, 8, 170, 179)
    red_min_saturation: int = 100
    red_min_value: int = 60
    # опущенная стрела (5 см над полом) ниже камеры: её красное видно ниже горизонта
    # хотя бы на boom_min_depression рад и не дальше boom_max_bearing рад от оси
    boom_min_depression: float = 0.026
    boom_max_bearing: float = 0.6
    # предметы выше камеры (блоки стройки, люди, флажок) пересекают горизонт, стрела — нет:
    # красное, которое непрерывно спускается по вертикали мира от tall_rows строк над
    # горизонтом (в кадре наклонённой камеры вертикали сходятся книзу), и tall_spread
    # пикселей рядом с ним стрелой не считаются
    tall_rows: int = 2
    tall_spread: int = 2
    # красное опущенной стрелы поперёк полосы: шире boom_min_width и не выше boom_max_height м;
    # пятна меньше boom_min_blob пикселей (шум камеры на тёмно-коричневом) не считаются
    boom_min_width: float = 0.12
    boom_max_height: float = 0.08
    boom_min_blob: int = 4
    # поднятая стрела (до 0.41 м) — красное выше горизонта на raised_min_elevation рад
    # и не дальше raised_max_bearing рад от оси; флажок опущенной стрелы так высоко не виден
    raised_min_elevation: float = 0.17
    raised_max_bearing: float = 0.7
    closed_pixels: int = 30
    open_pixels: int = 3
    raised_pixels: int = 20
    # стрела не поднята, а закрыта высоким предметом перед ней, если он закрывает больше
    # hidden_share столбцов, где её видели опущенной
    hidden_share: float = 0.3
    # дальность до стрелы по нижней кромке красного, если линию не видно
    boom_bottom: float = 0.042
    line_to_boom: float = 0.39
    # пока видна опущенная стрела, линией считается только белое не дальше line_boom_tolerance
    # от места, где её ждём по стреле (полоса блика или складка поперёк полосы — нет)
    line_boom_tolerance: float = 0.25
    # станция начинается, когда подтверждённая линия ближе start_distance
    # или start_frames кадров подряд видна опущенная стрела
    start_distance: float = 0.8
    start_frames: int = 2
    approach_speed: float = 0.08
    # передний край останавливается за stop_gap до ближней кромки линии
    stop_gap: float = 0.17
    # кадров подряд с поднятой стрелой, чтобы ехать
    open_frames: int = 5
    # проезд закончен, когда передний край ушёл за линию на pass_distance
    pass_distance: float = 0.8
    # стоим у линии, а опущенной стрелы с начала станции не было: через blind_wait с едем
    # дальше (это была не стоп-линия, или стрелу не различить, а судья её уже поднял) и
    # ищем шлагбаум ещё rearm_path м
    blind_wait: float = 6.0
    # поднятую стрелу можно и не увидеть (засветка от окна, стрела ушла вбок): едем и тогда,
    # когда clear_wait с подряд от красного опущенной стрелы осталось не больше clear_share,
    # остаток уже boom_min_width (основание стрелы, а не она сама) и её место не закрыто
    # высоким предметом
    clear_wait: float = 4.0
    clear_share: float = 0.3
    rearm_path: float = 3.0
    # табличка на конце стрелы (0.05 м шириной, выше плоскости лидара). True — положение
    # стрелы только по лидару: на трассе 23.12 сама стрела коричневая, а красное над
    # горизонтом (люди, мебель, верх таблички) камера принимала за поднятую
    flag_lidar: bool = False
    # табличка — отдельная группа точек не меньше flag_points и не шире flag_width м, до
    # flag_half_width м от курса, на flag_range м вперёд от оси колёс
    flag_range: tuple = (0.15, 1.45)
    flag_half_width: float = 0.17
    flag_width: float = 0.10
    flag_points: int = 3
    # от ближней кромки стоп-линии до таблички; передний край робота от оси колёс
    line_to_flag: float = 0.36
    front_x: float = 0.066
    # стоит на месте: scans сканов показали её на одном пути (разброс до flag_tolerance м)
    flag_scans: int = 3
    flag_tolerance: float = 0.08
    # станцию табличка начинает и без линии, если робот за эти сканы проехал flag_travel м
    flag_travel: float = 0.12
    # сканов подряд, где у линии перед роботом до места таблички и за ним пусто: поднята
    flag_open_scans: int = 8

    def validate(self):
        positive = (self.camera_height, self.camera_hfov, self.line_half_width,
                    self.line_max_thickness, self.line_max_distance, self.line_angle_step,
                    self.boom_max_bearing, self.raised_min_elevation, self.raised_max_bearing,
                    self.boom_min_width, self.boom_max_height, self.confirm_tolerance,
                    self.start_distance, self.approach_speed, self.stop_gap,
                    self.pass_distance, self.line_to_boom, self.blind_wait, self.rearm_path,
                    self.clear_wait,
                    self.line_boom_tolerance, self.confirm_max_turn)
        if not all(math.isfinite(v) and v > 0 for v in positive):
            raise ValueError('геометрия, скорость и дистанции шлагбаума должны быть > 0')
        if not 0 < self.line_min_fraction <= 1 or not 0 <= self.confirm_share <= 1 \
                or not 0 <= self.edge_sharpness <= 1 or not 0 <= self.hidden_share <= 1 \
                or not 0 <= self.clear_share < 1:
            raise ValueError('доли line_min_fraction, confirm_share, edge_sharpness, '
                             'hidden_share, clear_share вне [0, 1]')
        if not 0 <= self.line_min_thickness < self.line_max_thickness:
            raise ValueError('нужно 0 <= line_min_thickness < line_max_thickness')
        if not 0 <= self.line_max_angle < 1.0:
            raise ValueError('line_max_angle вне [0, 1) рад')
        if len(self.line_margin) != 2 or not 0 < self.line_margin[0] < self.line_margin[1]:
            raise ValueError('line_margin — пара 0 < ближняя < дальняя')
        if not 0 <= self.boom_bottom < self.camera_height:
            raise ValueError('boom_bottom должен быть ниже камеры')
        if not self.stop_gap < self.start_distance <= self.line_max_distance:
            raise ValueError('нужно stop_gap < start_distance <= line_max_distance')
        if len(self.red_hue) % 2 or not all(0 <= h <= 179 for h in self.red_hue):
            raise ValueError('red_hue задаётся парами в 0..179')
        if min(self.start_frames, self.open_frames, self.confirm_frames) < 1 \
                or self.confirm_travel < 0 or min(self.tall_rows, self.tall_spread) < 0 \
                or self.boom_min_blob < 0:
            raise ValueError('число кадров должно быть не меньше 1, путь и строки — не меньше 0')
        if not 0 <= self.open_pixels < self.closed_pixels:
            raise ValueError('нужно 0 <= open_pixels < closed_pixels')
        if len(self.flag_range) != 2 or not 0 <= self.flag_range[0] < self.flag_range[1] \
                or min(self.flag_half_width, self.flag_width, self.line_to_flag,
                       self.flag_tolerance) <= 0 or self.flag_travel < 0 \
                or min(self.flag_points, self.flag_scans, self.flag_open_scans) < 1:
            raise ValueError('flag_range — пара 0 <= ближняя < дальняя, размеры таблички > 0')


def focal(width, cfg):
    return width / 2 / math.tan(cfg.camera_hfov / 2)


def tilts(cfg):
    """Наклоны линии к перпендикуляру курса, которые проверяются, рад (0 — посередине)."""
    n = int(math.floor(cfg.line_max_angle / cfg.line_angle_step + 1e-9))
    return np.arange(-n, n + 1) * cfg.line_angle_step


def ground_grid(shape, cfg, step=0.01, lateral_points=25):
    """Точки пола поперёк курса при каждом наклоне: дальности, наклоны, строки, столбцы, вид."""
    height, width = shape[:2]
    f = focal(width, cfg)
    far = cfg.line_max_distance + cfg.line_max_thickness + cfg.line_margin[1]
    dist = np.arange(0.05, far + 1e-9, step)
    lat = np.linspace(-cfg.line_half_width, cfg.line_half_width, lateral_points)
    angles = tilts(cfg)
    # точка на линии с дальностью d на оси и наклоном a: вперёд d + lat * tan(a)
    fwd = dist[None, :, None] + lat[None, None, :] * np.tan(angles)[:, None, None]
    la = np.broadcast_to(lat, fwd.shape)
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    depth = c * fwd + s * cfg.camera_height
    u = width / 2 + f * la / depth
    v = height / 2 + f * (c * cfg.camera_height - s * fwd) / depth
    cols, rows = np.floor(u).astype(int), np.floor(v).astype(int)
    seen = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
    return dist, angles, np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1), seen


def runs(flags):
    """Отрезки [i, j) подряд идущих True."""
    edges = np.flatnonzero(np.diff(np.r_[0, flags.astype(np.int8), 0]))
    return list(zip(edges[::2], edges[1::2]))


def edge_step(value, inner, outer, cols):
    """Наибольший перепад яркости между соседними строками от строки inner до outer (±1)."""
    lo, hi = np.minimum(inner, outer) - 1, np.maximum(inner, outer) + 1
    rows = lo[None, :] + np.arange(int((hi - lo).max()) + 1)[:, None]
    inside = rows <= hi[None, :]
    profile = value[np.clip(rows, 0, value.shape[0] - 1), cols[None, :]].astype(int)
    steps = np.abs(np.diff(profile, axis=0))
    steps[~inside[1:]] = 0
    return steps.max(axis=0)


def stop_lines(image, cfg, grid=None, hsv=None):
    """Стоп-линии в кадре, ближние первыми: [(дальность от камеры до ближней кромки, наклон)]."""
    dist, angles, rows, cols, seen = grid if grid is not None else ground_grid(image.shape, cfg)
    if hsv is None:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    value = hsv[..., 2][rows, cols].astype(int)
    sat = hsv[..., 1][rows, cols]
    # уровень асфальта — нижний квартиль яркости пола перед роботом (линия занимает мало)
    mid = len(angles) // 2
    level = np.percentile(value[mid][seen[mid]], 25) if seen[mid].any() else 0.0
    white = seen & (sat <= cfg.white_max_saturation) \
        & (value >= max(cfg.white_min_value, level + cfg.white_contrast))
    # на дальностях, где сетка вне кадра, линии быть не может
    full = seen.all(axis=2)
    cover = white.mean(axis=2)
    step = dist[1] - dist[0]
    near = int(round(cfg.line_margin[0] / step))
    far = int(round(cfg.line_margin[1] / step))
    found = []
    for a in range(len(angles)):
        for i, j in runs(full[a] & (cover[a] >= cfg.line_min_fraction)):
            if dist[i] > cfg.line_max_distance + 1e-9:
                break
            thick = (j - i) * step
            if not cfg.line_min_thickness - 1e-9 <= thick <= cfg.line_max_thickness + 1e-9:
                continue
            if i - far < 0 or j - 1 + far >= len(dist) or not full[a, i - far:j + far].all():
                continue
            body = value[a, i:j][white[a, i:j]]
            ground = max(np.median(value[a, i - far:i - near + 1]),
                         np.median(value[a, j - 1 + near:j + far]))
            if np.median(body) - ground < cfg.edge_contrast:
                continue
            # перепад на ближней кромке (между точками i - 1 и i) и на дальней (j - 1 и j)
            # против полной разницы яркости линии и пола рядом
            steps = np.minimum(edge_step(hsv[..., 2], rows[a, i], rows[a, i - 1], cols[a, i]),
                               edge_step(hsv[..., 2], rows[a, j - 1], rows[a, j], cols[a, j - 1]))
            if np.median(steps) >= cfg.edge_sharpness * (np.percentile(body, 90) - ground):
                found.append((float(dist[i]), float(angles[a]), float(cover[a, i:j].mean())))
    # одна линия проходит при соседних наклонах: из близких по дальности — лучше закрытая
    found.sort()
    lines = []
    for d, a, c in found:
        if lines and d - lines[-1][0] <= cfg.line_max_thickness:
            if c > lines[-1][2]:
                lines[-1] = (lines[-1][0], a, c)
            continue
        lines.append((d, a, c))
    return [(d, a) for d, a, _ in lines]


def stop_line_distance(image, cfg, grid=None):
    """Дальность от камеры до ближней кромки ближней стоп-линии, м, или None."""
    lines = stop_lines(image, cfg, grid)
    return lines[0][0] if lines else None


def red_mask(bgr, cfg, hsv=None):
    if hsv is None:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0]
    hue = np.zeros(h.shape, bool)
    for lo, hi in zip(cfg.red_hue[::2], cfg.red_hue[1::2]):
        hue |= (h >= lo) & (h <= hi)
    return hue & (hsv[..., 1] >= cfg.red_min_saturation) & (hsv[..., 2] >= cfg.red_min_value)


@dataclass
class BoomView:
    """Красное в кадре: опущенная стрела (пикселей, нижняя строка, ширина, высота), поднятая."""

    down: int = 0
    up: int = 0
    bottom: int = None
    width: float = 0.0
    height: float = 0.0
    # столбцы кадра, где красное стрелы, и столбцы, закрытые высоким красным внизу кадра
    cols: tuple = None
    hidden: object = None


FANS = {}


def fan_maps(shape, cfg):
    """Отображения кадр -> «веер» и обратно: в веере вертикали мира идут по столбцам."""
    height, width = shape[:2]
    key = (height, width, cfg.camera_pitch, cfg.camera_hfov)
    if key not in FANS:
        f = focal(width, cfg)
        v, u = np.mgrid[0:height, 0:width].astype(np.float32)
        # вертикали сходятся в точке под кадром; на горизонте масштаб 1
        vanish = height / 2 + f / math.tan(max(cfg.camera_pitch, 1e-3))
        horizon = height / 2 - f * math.tan(cfg.camera_pitch)
        scale = (vanish - v) / (vanish - horizon)
        FANS[key] = ((width / 2 + (u - width / 2) * scale, v),
                     (width / 2 + (u - width / 2) / scale, v))
    return FANS[key]


def tall_mask(red, top, cfg):
    """Красное, непрерывно идущее вниз по вертикали мира от строки top (высокие предметы)."""
    to_fan, to_image = fan_maps(red.shape, cfg)
    fan = cv2.remap(red.astype(np.uint8), *to_fan, cv2.INTER_NEAREST)
    tall = np.zeros_like(fan)
    tall[top:] = np.cumprod(fan[top:], axis=0)
    if cfg.tall_spread:
        tall = cv2.dilate(tall, np.ones((1, 2 * cfg.tall_spread + 1), np.uint8))
    return cv2.remap(tall, *to_image, cv2.INTER_NEAREST).astype(bool)


def sector(width, f, bearing):
    half = f * math.tan(bearing)
    return max(0, int(width / 2 - half)), min(width, int(width / 2 + half) + 1)


def boom_pixels(image, cfg, hsv=None):
    """Красное опущенной стрелы (внизу перед роботом) и поднятой (высоко), BoomView."""
    height, width = image.shape[:2]
    f = focal(width, cfg)
    row = int(math.ceil(height / 2 + f * math.tan(cfg.boom_min_depression - cfg.camera_pitch)))
    row = min(max(row, 0), height)
    left, right = sector(width, f, cfg.boom_max_bearing)
    red = red_mask(image, cfg, hsv)
    # высокие предметы: красное, непрерывно идущее вниз от строки над горизонтом
    top = max(0, int(round(height / 2 - f * math.tan(cfg.camera_pitch))) - cfg.tall_rows)
    tall = tall_mask(red, top, cfg)[row:]
    low = red[row:] & ~tall
    low[:, :left] = False
    low[:, right:] = False
    if cfg.boom_min_blob > 1 and low.any():
        count, labels, stats, _ = cv2.connectedComponentsWithStats(low.astype(np.uint8))
        small = np.flatnonzero(stats[:, cv2.CC_STAT_AREA] < cfg.boom_min_blob)
        low &= ~np.isin(labels, small[small > 0])
    view = BoomView(down=int(np.count_nonzero(low)), hidden=tall.any(axis=0))
    high = int(height / 2 - f * math.tan(cfg.raised_min_elevation + cfg.camera_pitch))
    up_left, up_right = sector(width, f, cfg.raised_max_bearing)
    view.up = int(np.count_nonzero(red[:max(high, 0), up_left:up_right]))
    if view.down:
        lines = np.flatnonzero(low.any(axis=1))
        view.bottom = row + int(lines[-1])
        ahead = boom_distance(view.bottom, height, width, cfg)
        if ahead is not None:
            cols = np.flatnonzero(low.any(axis=0))
            view.cols = (int(cols[0]), int(cols[-1]) + 1)
            c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
            depth = c * ahead + s * (cfg.camera_height - cfg.boom_bottom)
            view.width = (cols[-1] - cols[0] + 1) * depth / f
            top_angle = cfg.camera_pitch + math.atan((row + int(lines[0]) + 0.5 - height / 2) / f)
            view.height = cfg.camera_height - ahead * math.tan(top_angle) - cfg.boom_bottom
    return view


def boom_state(view, cfg, cols=None):
    """Положение стрелы: 'closed', 'open' или None, если по кадру не понять."""
    # cols — столбцы, где стрелу последний раз видели опущенной: если их закрыл высокий
    # красный предмет (человек перед стрелой), её исчезновение ещё не значит, что её подняли
    if view.down >= cfg.closed_pixels and view.width >= cfg.boom_min_width \
            and view.height <= cfg.boom_max_height:
        return CLOSED
    if view.down <= cfg.open_pixels and view.up >= cfg.raised_pixels:
        return None if boom_hidden(view, cfg, cols) else OPEN
    return None


def boom_hidden(view, cfg, cols):
    return cols is not None and view.hidden is not None \
        and bool(view.hidden[cols[0]:cols[1]].mean() > cfg.hidden_share)


def boom_distance(bottom, height, width, cfg):
    """Дальность от камеры до стрелы по нижней строке её красного, м, или None."""
    f = focal(width, cfg)
    depression = cfg.camera_pitch + math.atan((bottom + 0.5 - height / 2) / f)
    if depression <= 0:
        return None
    return (cfg.camera_height - cfg.boom_bottom) / math.tan(depression)


def boom_line_distance(bottom, height, width, cfg):
    """Дальность до стоп-линии по нижней строке красного опущенной стрелы."""
    ahead = boom_distance(bottom, height, width, cfg)
    return None if ahead is None else ahead - cfg.line_to_boom


def find_flag(points, cfg):
    """Табличка на конце опущенной стрелы: (вперёд, влево) от оси колёс или None."""
    if points is None or len(points) == 0:
        return None
    pts = np.asarray(points, dtype=float)
    # с запасом вбок: край стены или человека, попавший в полосу, — не узкий предмет
    pts = pts[(pts[:, 0] >= cfg.flag_range[0]) & (pts[:, 0] <= cfg.flag_range[1] + 0.1)
              & (np.abs(pts[:, 1]) <= cfg.flag_half_width + 2 * cfg.flag_width)]
    if len(pts) == 0:
        return None
    pts = pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))]
    gaps = np.hypot(*np.diff(pts, axis=0).T) > 0.07
    found = []
    for group in np.split(pts, np.flatnonzero(gaps) + 1):
        x, y = group.mean(axis=0)
        if len(group) >= cfg.flag_points and np.hypot(*np.ptp(group, axis=0)) <= cfg.flag_width \
                and abs(y) <= cfg.flag_half_width and x <= cfg.flag_range[1]:
            found.append((float(x), float(y)))
    return min(found) if found else None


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
        # последние кадры: (путь в момент кадра, положения найденных линий на пути)
        self.marks = []
        # подтверждённая линия на пути; линия, у которой стрелы не оказалось
        self.confirmed = None
        self.ignored = None
        # путь, на котором передний край дойдёт до ближней кромки линии
        self.line_path = None
        self.boom = None
        self.clear = False
        # столбцы кадра, где опущенную стрелу видели последний раз; оценки положения линии
        # на пути по опущенной стреле: (путь кадра, положение)
        self.boom_cols = None
        self.boom_marks = []
        self.seen = 0
        self.opened = 0
        self.closed_seen = False
        # пиксели опущенной стрелы (наибольшее) и сколько секунд подряд её не видно
        self.closed_down = 0
        self.clear_since = None
        self.clear_time = 0.0
        self.wait_since = None
        self.seek_from = None
        self.note = ''
        # табличка стрелы по лидару: последний скан; где её видели — (путь робота, её место
        # на пути, влево, курс); место опущенной таблички на пути и вбок
        self.scan_stamp = None
        self.flag_marks = []
        self.flag_path = None
        self.flag_side = 0.0
        self.flag_ready = False

    def measure(self, image):
        """(дальности до линий, ближние первыми; положение стрелы; дальность до линии по ней)."""
        if self.grid_shape != image.shape[:2]:
            self.grid = ground_grid(image.shape, self.cfg)
            self.grid_shape = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        lines = [d for d, _ in stop_lines(image, self.cfg, self.grid, hsv)]
        view = boom_pixels(image, self.cfg, hsv)
        state = boom_state(view, self.cfg, self.boom_cols)
        by_boom = None
        gone = view.down <= self.cfg.clear_share * self.closed_down \
            and (view.width or 0.0) < self.cfg.boom_min_width
        self.clear = state != CLOSED and gone and not boom_hidden(view, self.cfg, self.boom_cols)
        if state == CLOSED:
            self.closed_down = max(self.closed_down, view.down)
            self.boom_cols = view.cols
            by_boom = boom_line_distance(view.bottom, image.shape[0], image.shape[1], self.cfg)
        return lines, state, by_boom

    def confirm(self, here, lines, yaw=0.0):
        """Запомнить линии кадра; положение подтверждённой линии на пути или None."""
        cfg = self.cfg
        tol = cfg.confirm_tolerance
        spots = [here + d for d in lines
                 if self.ignored is None or abs(here + d - self.ignored) > 2 * tol]
        keep = 4 * max(cfg.confirm_travel, 0.05)
        self.marks = [m for m in self.marks if here - m[0] <= keep][-59:] + [(here, spots, yaw)]
        # ближе 0.11 м сетка не проверяет кромку, дальше line_max_distance не ищет
        nearest = 0.05 + cfg.line_margin[1]
        expected = self.boom_line()
        for p in spots:
            if expected is not None and abs(p - expected) > cfg.line_boom_tolerance:
                continue
            view = [m for m in self.marks if nearest <= p - m[0] <= cfg.line_max_distance]
            hits = [(m[0], min(m[1], key=lambda q: abs(q - p)), m[2]) for m in view if m[1]]
            hits = [hit for hit in hits if abs(hit[1] - p) <= tol]
            if len(hits) < max(cfg.confirm_frames, cfg.confirm_share * len(view)):
                continue
            turn = [math.atan2(math.sin(hit[2] - yaw), math.cos(hit[2] - yaw)) for hit in hits]
            if max(turn) - min(turn) > cfg.confirm_max_turn:
                continue
            if hits[-1][0] - hits[0][0] >= cfg.confirm_travel - 1e-9:
                # чем ближе линия, тем точнее она видна: считаются последние находки
                return float(np.median([hit[1] for hit in hits[-9:]]))
        return None

    def boom_line(self):
        """Положение линии на пути по последним кадрам с опущенной стрелой или None."""
        if len(self.boom_marks) < 2:
            return None
        return float(np.median([p for _, p in self.boom_marks]))

    def look_scan(self, obs):
        """Положение стрелы по табличке в новом скане."""
        cfg = self.cfg
        if obs.scan_xy is None or obs.scan_stamp == self.scan_stamp:
            return
        self.scan_stamp = obs.scan_stamp
        lag = 0.0 if obs.scan_stamp is None else max(0.0, obs.now - obs.scan_stamp)
        here = obs.path - lag * max(0.0, obs.speed)
        flag = find_flag(obs.scan_xy, cfg)
        self.boom = None
        if flag is not None:
            place = here + flag[0] - cfg.front_x
            self.flag_marks = [m for m in self.flag_marks if here - m[0] <= 1.0][-29:] \
                + [(here, place, flag[1], obs.yaw)]
            same = [m for m in self.flag_marks if abs(m[1] - place) <= cfg.flag_tolerance]
            moved = self.phase in (WAIT, PASS) and self.flag_path is not None \
                and abs(place - self.flag_path) > 2 * cfg.flag_tolerance
            if len(same) >= cfg.flag_scans and not moved:
                self.boom, self.closed_seen = CLOSED, True
                self.flag_path = float(np.median([m[1] for m in same]))
                self.flag_side = flag[1]
                turn = [math.atan2(math.sin(m[3] - obs.yaw), math.cos(m[3] - obs.yaw))
                        for m in same]
                self.flag_ready = same[-1][0] - same[0][0] >= cfg.flag_travel \
                    and max(turn) - min(turn) <= 2 * cfg.confirm_max_turn \
                    and self.flag_path - here <= cfg.line_to_flag + cfg.start_distance
                self.boom_marks = [m for m in self.boom_marks if here - m[0] <= 1.0][-6:] \
                    + [(here, self.flag_path - cfg.line_to_flag)]
        self.flag_ready = self.flag_ready and self.boom == CLOSED
        # поднята: стоим у линии, и до места таблички и чуть за ним в полосе ничего нет
        # (предмет ближе её места может её закрывать)
        self.opened = 0 if self.phase != WAIT or self.flag_path is None \
            or self.blocked(obs.scan_xy, self.flag_path - here + cfg.front_x) \
            else self.opened + 1

    def blocked(self, points, ahead):
        """Есть ли в полосе точки до места таблички (ahead от оси колёс) включительно."""
        cfg = self.cfg
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        half = max(cfg.flag_half_width, abs(self.flag_side) + 0.06)
        return int(((pts[:, 0] >= cfg.front_x) & (np.abs(pts[:, 1]) <= half)
                    & (pts[:, 0] <= ahead + 2 * cfg.flag_tolerance)).sum()) >= 2

    def look(self, obs):
        """Обработать новые скан и кадр, если они пришли."""
        if self.cfg.flag_lidar:
            self.look_scan(obs)
        self.look_image(obs)

    def look_image(self, obs):
        if obs.image is None or obs.image_stamp == self.stamp:
            return
        self.stamp = obs.image_stamp
        lines, boom, by_boom = self.measure(obs.image)
        lidar = self.cfg.flag_lidar
        if lidar:
            by_boom, self.clear = None, False
        else:
            self.boom = boom
        # кадр снят чуть раньше шага: путь в момент кадра
        lag = 0.0 if obs.image_stamp is None else max(0.0, obs.now - obs.image_stamp)
        here = obs.path - lag * max(0.0, obs.speed)
        # оценки линии по стреле за последний метр пути
        self.boom_marks = [m for m in self.boom_marks if here - m[0] <= 1.0][-7:]
        if by_boom is not None:
            self.boom_marks.append((here, here + by_boom))
        line = self.confirm(here, lines, obs.yaw)
        if line is not None:
            self.confirmed = line
        expected = self.boom_line()
        if self.confirmed is not None and expected is not None \
                and abs(self.confirmed - expected) > self.cfg.line_boom_tolerance:
            self.confirmed = None  # стрела говорит, что линия не там
        near = self.confirmed is not None \
            and 0.0 < self.confirmed - obs.path <= self.cfg.start_distance
        closed = self.flag_ready if lidar else self.boom == CLOSED
        self.seen = self.seen + 1 if near or closed else 0
        # поднятую стрелу считаем только у линии: дальше красное над горизонтом может быть
        # человеком, а опущенная стрела ещё не видна
        at_line = near or self.phase in (WAIT, PASS)
        if not lidar:
            self.opened = self.opened + 1 if self.boom == OPEN and at_line else 0
        if self.boom == CLOSED:
            self.closed_seen = True
        if not self.clear:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = obs.now
        self.clear_time = 0.0 if self.clear_since is None else obs.now - self.clear_since
        if self.phase in (None, SEEK, APPROACH):
            if self.confirmed is not None:
                self.line_path = self.confirmed
            elif expected is not None:
                self.line_path = expected  # линии ещё нет: оценка по опущенной стреле

    def should_start(self, obs):
        self.look(obs)
        if self.seen < self.cfg.start_frames:
            return False
        self.closed_seen = self.boom == CLOSED or self.flag_path is not None
        return True

    def lane(self, obs, speed):
        if obs.lane_linear <= 0.0:
            return 0.0, obs.lane_angular  # полоса потеряна: стоим или ищем
        return min(obs.lane_linear, speed), obs.lane_angular

    def rearm(self, obs):
        """Стрелы у линии не оказалось: забыть линию и искать шлагбаум дальше."""
        self.ignored = self.line_path
        self.confirmed = self.line_path = None
        self.marks = []
        self.seen = 0
        self.phase = SEEK
        self.seek_from = obs.path

    def step(self, obs):
        self.look(obs)
        cfg = self.cfg
        if self.phase is None:
            self.phase = APPROACH
        if self.phase == SEEK:
            if self.seen >= cfg.start_frames:
                self.phase = APPROACH
                self.closed_seen = self.boom == CLOSED or self.flag_path is not None
            elif obs.path - self.seek_from > cfg.rearm_path:
                return None
        if self.phase == APPROACH:
            # поднятая стрела у подтверждённой линии — проезжаем не останавливаясь
            if self.confirmed is not None and self.opened >= cfg.open_frames:
                self.phase = PASS
            elif self.line_path is not None and obs.path >= self.line_path - cfg.stop_gap:
                self.phase = WAIT
                self.wait_since = obs.now
        elif self.phase == WAIT:
            expected = self.boom_line()
            if self.opened >= (cfg.flag_open_scans if cfg.flag_lidar else cfg.open_frames) \
                    or self.closed_seen and self.clear_time >= cfg.clear_wait:
                self.phase = PASS
            elif expected is not None \
                    and obs.path < expected - cfg.stop_gap - cfg.line_boom_tolerance:
                # встали не у той линии: стрела ещё далеко — подъезжаем дальше
                self.phase = APPROACH
                self.line_path = self.confirmed = None
            elif not self.closed_seen and obs.now - self.wait_since >= cfg.blind_wait:
                self.rearm(obs)
        elif self.phase == PASS and self.boom == CLOSED:
            self.phase = WAIT  # стрелу опустили снова
            self.wait_since = obs.now
        line = '' if self.confirmed is None else f', линия на {self.confirmed:.2f}'
        self.note = f'{self.phase}, стрела {self.boom}{line}'
        if self.phase == SEEK:
            return self.lane(obs, obs.lane_linear)
        if self.phase == APPROACH:
            return self.lane(obs, cfg.approach_speed)
        if self.phase == WAIT:
            return 0.0, 0.0
        if self.line_path is None:
            self.line_path = obs.path  # линию так и не увидели: отсчёт отсюда
        if obs.path >= self.line_path + cfg.pass_distance:
            return None
        return self.lane(obs, obs.lane_linear)
