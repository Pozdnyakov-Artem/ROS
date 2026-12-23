"""Парковка передом: выбор свободной клетки, заезд, стоянка и выезд обратно на полосу."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from robocar_mission.mission import Station

# фазы станции
FIND = 'FIND'
APPROACH = 'APPROACH'
TURN_IN = 'TURN_IN'
TURN_BACK = 'TURN_BACK'
ENTER = 'ENTER'
HOLD = 'HOLD'
EXIT = 'EXIT'
TURN_OUT = 'TURN_OUT'


@dataclass(frozen=True)
class ParkingConfig:
    # камера robocar: над полом 0.103 м, наклон 0.20 рад, HFOV 115 градусов
    camera_x: float = 0.06
    camera_height: float = 0.103
    camera_pitch: float = 0.20
    camera_hfov: float = 2.0071286
    # лидар в base_link (для оценки центра короба важна точка обзора)
    lidar_x: float = -0.130
    # синие клетки: оттенок и V в blue_lower..blue_upper; насыщенность и цветность (max - min
    # по BGR) выше, чем у асфальта перед роботом: S >= S асфальта + blue_s_margin (не меньше
    # blue_lower[1]), цветность >= цветность асфальта * blue_chroma_ratio (не меньше
    # blue_min_chroma). Тёмно-синий асфальт настоящей трассы того же тона, но бледнее;
    # общая яркость и баланс белого меняют S и цветность обоих, а не их разницу. Кадр перед
    # этим сглаживается окном blue_blur (шум камеры в темноте)
    blue_lower: tuple = (95, 50, 50)
    blue_upper: tuple = (118, 255, 255)
    blue_min_chroma: int = 15
    blue_s_margin: int = 35
    blue_chroma_ratio: float = 1.8
    blue_blur: int = 5
    # клетки светлее асфальта: V не меньше V асфальта перед роботом * blue_value_ratio (на
    # настоящей трассе клетки бледные, зато заметно светлее асфальта); 0 — не проверять
    blue_value_ratio: float = 0.0
    # ближний край клеток ищется на линиях вперёд edge_near..edge_far через edge_step
    edge_near: float = 0.45
    edge_far: float = 1.2
    edge_step: float = 0.05
    edge_left: tuple = (0.2, 1.3)
    edge_rows: int = 8
    # начало станции: край клеток слева на таком расстоянии и почти параллелен курсу
    edge_distance: tuple = (0.25, 0.6)
    edge_angle: float = 0.26
    # пол перед краем клеток: на прямой парковки клетки прилегают к полосе (асфальт), на
    # верхней прямой и спуске перед ними светлый пол острова за сплошной жёлтой лентой.
    # Остров, если в полосе gap_depth от края к роботу доля светлого пола не меньше gap_light
    # или в полосе tape_depth доля жёлтой ленты (по длине) не меньше gap_tape. Светлый пол —
    # S <= floor_light[0], V >= floor_light[1], ярче асфальта перед роботом в floor_value_ratio
    # раз и бледнее его в floor_chroma_ratio раз (блик на асфальте сохраняет его синеву, а
    # общая яркость кадра на отношения не влияет)
    gap_depth: tuple = (0.03, 0.13)
    floor_light: tuple = (60, 60)
    floor_value_ratio: float = 1.2
    floor_chroma_ratio: float = 0.7
    gap_light: float = 0.3
    tape_depth: tuple = (0.15, 0.40)
    tape_hue: tuple = (16, 35)
    tape_min_saturation: int = 80
    gap_tape: float = 0.5
    # край — граница ряда: в полосе gap_depth перед ним синего не больше gap_blue (иначе
    # прямая прошла через клетки, например по углу ряда, когда робот смотрит на него наискось)
    gap_blue: float = 0.3
    # столько кадров подряд для начала станции и для решения о клетке
    start_frames: int = 3
    decide_frames: int = 3
    # короб занятой клетки: размер вдоль ряда и поперёк, глубина центра от края клеток
    marker_size: tuple = (0.12, 0.18)
    marker_depth: float = 0.37
    marker_tolerance: float = 0.15
    marker_points: int = 5
    # шаг клеток вдоль ряда
    cell_pitch: float = 0.54
    # решение о клетке, когда короб впереди не дальше decide_ahead
    decide_ahead: float = 0.8
    # проба синего за коробом через клетку: полуширина вдоль ряда и глубина от края
    probe_half: float = 0.12
    probe_depth: tuple = (0.06, 0.30)
    probe_min_samples: int = 20
    blue_yes: float = 0.6
    blue_no: float = 0.25
    # base_link при стоянке глубже центра короба на столько (корпус по центру клетки)
    park_offset: float = 0.04
    # середина полосы ближе центра короба на столько: туда выезжать из клетки
    lane_depth: float = 0.81
    # движение
    drive_speed: float = 0.22
    min_speed: float = 0.03
    turn_rate: float = 1.2
    min_turn: float = 0.2
    k_distance: float = 1.5
    k_heading: float = 2.0
    k_lateral: float = 2.0
    position_tolerance: float = 0.01
    yaw_tolerance: float = 0.03
    # стоянка: регламент — не меньше 2 с после полной остановки
    hold_time: float = 2.5
    still_speed: float = 0.005
    # сдаться, если за столько метров после начала короб и клетка не найдены
    give_up_path: float = 2.0
    # короба нет (обе клетки пустые или препятствие не похоже на короб): клетки отсчитываются
    # от дальнего конца ряда, когда он ближе empty_decide м впереди; занята клетка, в которой
    # лидар видит не меньше marker_points точек; обе пустые — empty_side (+1 дальняя, -1
    # ближняя). Вблизи конец виден точнее (в 0.7 м пиксель кадра — 2.5 см, в 0.9 м — 4 см),
    # но ближе 0.6 м ряд сбоку уже вне кадра. 0 — без короба не парковаться
    empty_decide: float = 0.0
    empty_side: int = 1
    # конец ряда ищется на empty_range м вперёд вдоль края: за ним end_gap м совсем без
    # синего (разделительная линия и блик на бледной клетке короче), перед ним на той же
    # длине не меньше end_run м уверенно синего (у самого конца клетка в кадре тонкая и
    # бледнеет, поэтому вплотную к нему достаточно следов синего)
    empty_range: tuple = (0.2, 1.5)
    end_gap: float = 0.30
    end_run: float = 0.12
    # полоса у самого края клеток: предмет в глубине клетки её от камеры не закрывает
    end_depth: tuple = (0.04, 0.22)
    # конец ряда по границе «синяя клетка — белое поле за ней»: на настоящем глянцевом полу
    # отражение синей стены того же цвета, что клетки, и ближний край ряда по цвету не найти, а
    # эта граница резкая. Белое — V не меньше step_white * V асфальта и S не больше
    # step_white_s; синее — цветность не меньше step_chroma и V не меньше step_value * V
    # асфальта. 0 — искать ряд по ближнему краю
    step_white: float = 0.0
    step_white_s: int = 70
    step_chroma: int = 55
    step_value: float = 1.05
    # граница ищется на лучах вдоль полосы, отстоящих влево на step_left, м
    step_left: tuple = (0.50, 0.80)
    # жёлтая лента вдоль ряда: тон от и до, наименьшая S; от её видимого края до клеток
    step_yellow: tuple = (8, 35, 28)
    tape_gap: float = 0.11
    # станция включается, когда до конца ряда вперёд не больше step_start м
    step_start: float = 1.25
    # точки лидара в клетке: отступ от её границ вдоль ряда и глубина от края клеток
    cell_inset: float = 0.08
    cell_depth: tuple = (0.10, 0.62)

    def validate(self):
        positive = (self.camera_height, self.camera_hfov, self.edge_step, self.edge_angle,
                    self.marker_depth, self.marker_tolerance, self.cell_pitch, self.lane_depth,
                    self.probe_half, self.drive_speed, self.min_speed, self.turn_rate,
                    self.min_turn, self.k_distance, self.k_heading, self.position_tolerance,
                    self.yaw_tolerance, self.hold_time, self.still_speed, self.give_up_path)
        if not all(math.isfinite(v) and v > 0 for v in positive):
            raise ValueError('параметры парковки должны быть положительными')
        if not 0 < self.edge_near < self.edge_far:
            raise ValueError('edge_near < edge_far')
        pairs = (self.edge_left, self.edge_distance, self.probe_depth, self.gap_depth,
                 self.tape_depth, self.tape_hue, self.marker_size, self.floor_light)
        if not all(len(p) == 2 and p[0] < p[1] for p in pairs[:6]) \
                or len(pairs[6]) != 2 or len(pairs[7]) != 2:
            raise ValueError('диапазоны задаются парами (меньшее, большее)')
        if len(self.empty_range) != 2 or not 0 < self.empty_range[0] < self.empty_range[1] \
                or len(self.cell_depth) != 2 or not 0 <= self.cell_depth[0] < self.cell_depth[1] \
                or len(self.end_depth) != 2 or not 0 <= self.end_depth[0] < self.end_depth[1]:
            raise ValueError('empty_range, cell_depth и end_depth — пары (меньшее, большее)')
        if min(self.empty_decide, self.blue_value_ratio) < 0 \
                or self.empty_side not in (-1, 1) or min(self.end_gap, self.end_run) <= 0 \
                or not 0 <= self.cell_inset < self.cell_pitch / 2:
            raise ValueError('empty_decide и blue_value_ratio >= 0, empty_side +-1, '
                             'end_gap и end_run > 0, cell_inset меньше половины клетки')
        if self.step_white < 0 or len(self.step_left) != 2 \
                or not 0 < self.step_left[0] < self.step_left[1] or self.step_start <= 0:
            raise ValueError('step_white >= 0, step_left — пара (меньшее, большее)')
        if not 0 <= self.blue_no < self.blue_yes <= 1 or not 0 <= self.gap_light <= 1 \
                or not 0 <= self.gap_tape <= 1 or not 0 <= self.gap_blue <= 1:
            raise ValueError('нужно 0 <= blue_no < blue_yes <= 1, доли gap_* в [0, 1]')
        if min(self.blue_blur, self.blue_s_margin, self.blue_min_chroma) < 0:
            raise ValueError('blue_blur, blue_s_margin, blue_min_chroma не меньше 0')
        if min(self.floor_value_ratio, self.floor_chroma_ratio, self.blue_chroma_ratio) <= 0:
            raise ValueError('отношения светлого пола к асфальту должны быть > 0')
        if self.min_speed > self.drive_speed or self.drive_speed > 0.25:
            raise ValueError('скорость заезда в (min_speed, 0.25]: назад адаптер даёт до 0.25')
        counts = (self.marker_points, self.probe_min_samples, self.start_frames,
                  self.decide_frames)
        if self.edge_rows < 3 or min(counts) < 1:
            raise ValueError('слишком мало строк или точек')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def project(fwd, left, cfg, width=640, height=480):
    """Точки пола (вперёд, влево) в base_link -> пиксели (u, v); NaN, если за камерой."""
    f = width / (2.0 * math.tan(cfg.camera_hfov / 2.0))
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    ahead = np.asarray(fwd, dtype=float) - cfg.camera_x
    depth = c * ahead + s * cfg.camera_height
    vertical = c * cfg.camera_height - s * ahead
    ok = depth > 1e-3
    depth = np.where(ok, depth, np.nan)
    u = (width - 1) / 2 - f * np.asarray(left, dtype=float) / depth
    v = (height - 1) / 2 + f * vertical / depth
    return u, v


def sample(mask, fwd, left, cfg):
    """Значения маски в точках пола и признак попадания точки в кадр."""
    height, width = mask.shape
    u, v = project(fwd, left, cfg, width, height)
    inside = np.isfinite(u) & np.isfinite(v)
    ui = np.where(inside, np.round(np.nan_to_num(u)), -1).astype(int)
    vi = np.where(inside, np.round(np.nan_to_num(v)), -1).astype(int)
    inside &= (ui >= 0) & (ui < width) & (vi >= 0) & (vi < height)
    hit = np.zeros(inside.shape, dtype=bool)
    hit[inside] = mask[vi[inside], ui[inside]] > 0
    return hit, inside


def chroma(image):
    """Цветность пикселей: max - min по каналам BGR."""
    return (image.max(axis=2) - image.min(axis=2)).astype(np.int16)


def blue_mask(image, cfg):
    if cfg.blue_blur > 1:
        image = cv2.medianBlur(image, cfg.blue_blur)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    colour = chroma(image)
    value, tint, sat = lane_floor(hsv, colour, cfg)
    lower = np.array(cfg.blue_lower, np.uint8)
    lower[1] = min(255, max(cfg.blue_lower[1], int(sat + cfg.blue_s_margin)))
    mask = cv2.inRange(hsv, lower, np.array(cfg.blue_upper, np.uint8))
    mask[colour < max(cfg.blue_min_chroma, cfg.blue_chroma_ratio * tint)] = 0
    if cfg.blue_value_ratio > 0:
        mask[hsv[..., 2] < cfg.blue_value_ratio * value] = 0
    return mask


def lane_floor(hsv, colour, cfg):
    """Яркость, цветность и S асфальта перед роботом (0.2..0.6 м вперёд, +-0.15 м вбок)."""
    fwd, left = np.meshgrid(np.linspace(0.2, 0.6, 9), np.linspace(-0.15, 0.15, 7))
    height, width = hsv.shape[:2]
    u, v = project(fwd, left, cfg, width, height)
    ui, vi = np.round(u).astype(int), np.round(v).astype(int)
    ok = (ui >= 0) & (ui < width) & (vi >= 0) & (vi < height)
    if not ok.any():
        return 0.0, 0.0, 0.0
    ui, vi = ui[ok], vi[ok]
    # асфальт — самое тёмное из того, что обычно перед роботом (стрелки, линии светлее)
    return (float(np.percentile(hsv[vi, ui, 2], 25)), float(np.median(colour[vi, ui])),
            float(np.median(hsv[vi, ui, 1])))


def light_mask(image, cfg):
    """Светлый ненасыщенный пол (остров между полосами): светлее и бледнее асфальта полосы."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    colour = chroma(image)
    value, tint, _ = lane_floor(hsv, colour, cfg)
    mask = cv2.inRange(hsv, np.array((0, 0, cfg.floor_light[1]), np.uint8),
                       np.array((179, cfg.floor_light[0], 255), np.uint8))
    mask[(hsv[..., 2] < cfg.floor_value_ratio * value)
         | (colour > cfg.floor_chroma_ratio * tint)] = 0
    return mask


def tape_mask(image, cfg):
    """Жёлтая лента."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.array((cfg.tape_hue[0], cfg.tape_min_saturation, 60), np.uint8),
                       np.array((cfg.tape_hue[1], 255, 255), np.uint8))


def before_edge(mask, edge, depth, cfg, rows=6):
    """Попадания маски в полосе depth перед ближним краем клеток: (строки по длине) x глубина."""
    u = np.array([math.cos(edge.angle), math.sin(edge.angle)])
    n = np.array([-math.sin(edge.angle), math.cos(edge.angle)])
    along = np.arange(cfg.edge_near, cfg.edge_far + 1e-9, cfg.edge_step)
    dd, aa = np.meshgrid(edge.distance - np.linspace(depth[0], depth[1], rows), along)
    pts = aa[..., None] * u + dd[..., None] * n
    return sample(mask, pts[..., 0], pts[..., 1], cfg)


def gap_light(mask, edge, cfg):
    """Доля маски (светлый пол, синее) в полосе gap_depth перед краем клеток или None."""
    hit, inside = before_edge(mask, edge, cfg.gap_depth, cfg)
    if inside.sum() < 20:
        return None
    return float(hit[inside].mean())


def gap_tape(mask, edge, cfg):
    """Доля длины полосы tape_depth перед краем клеток, где есть жёлтая лента, или None."""
    hit, inside = before_edge(mask, edge, cfg.tape_depth, cfg, rows=26)
    seen = inside.any(axis=1)
    if seen.sum() < 5:
        return None
    return float((hit & inside).any(axis=1)[seen].mean())


def island_before(image, edge, cfg):
    """Перед краем клеток светлый пол острова или его жёлтая лента (не та прямая)."""
    light = gap_light(light_mask(image, cfg), edge, cfg)
    tape = gap_tape(tape_mask(image, cfg), edge, cfg)
    if light is None and tape is None:
        return True  # пол перед краем не виден — не начинать
    return (light is not None and light >= cfg.gap_light) \
        or (tape is not None and tape >= cfg.gap_tape)


@dataclass
class Edge:
    """Ближний край ряда клеток в base_link: расстояние до линии и её угол к курсу."""

    distance: float
    angle: float
    rows: int


def near_edge(mask, cfg):
    """Прямая ближнего края синих клеток слева или None."""
    fwd = np.arange(cfg.edge_near, cfg.edge_far + 1e-9, cfg.edge_step)
    left = np.arange(cfg.edge_left[0], cfg.edge_left[1], 0.01)
    grid_f, grid_l = np.meshgrid(fwd, left, indexing='ij')
    hit, _ = sample(mask, grid_f, grid_l, cfg)
    # край — начало первой серии из трёх синих точек на строке; перед ним пол не синий:
    # строки, синие с самого начала (у горизонта синева отражённых стен), не в счёт
    run = hit[:, :-2] & hit[:, 1:-1] & hit[:, 2:]
    found = run.any(axis=1) & (np.argmax(run, axis=1) >= 3)
    if found.sum() < cfg.edge_rows:
        return None
    f = fwd[found]
    lat = left[np.argmax(run[found], axis=1)]
    slope, offset = np.polyfit(f, lat, 1)
    keep = np.abs(lat - (offset + slope * f)) < 0.03
    if keep.sum() < cfg.edge_rows:
        return None
    slope, offset = np.polyfit(f[keep], lat[keep], 1)
    angle = math.atan(slope)
    return Edge(distance=offset * math.cos(angle), angle=angle, rows=int(keep.sum()))


def clusters(points, gap=0.08):
    """Связные группы точек (расстояние между соседями меньше gap), крупные первыми."""
    left = list(range(len(points)))
    groups = []
    while left:
        group = [left.pop()]
        i = 0
        while i < len(group):
            d = np.hypot(*(points[left] - points[group[i]]).T) if left else np.array([])
            near = [left[k] for k in np.flatnonzero(d < gap)]
            left = [j for j in left if j not in near]
            group += near
            i += 1
        groups.append(points[group])
    return sorted(groups, key=len, reverse=True)


def box_center(points, viewpoint, size):
    """Центр короба, стороны которого параллельны осям, по видимым из viewpoint граням."""
    center = []
    for k in range(2):
        rel = points[:, k] - viewpoint[k]
        lo, hi = points[:, k].min(), points[:, k].max()
        if (rel > 0).all():
            center.append(lo + size[k] / 2)  # видна ближняя грань
        elif (rel < 0).all():
            center.append(hi - size[k] / 2)
        else:
            center.append((lo + hi) / 2)  # видна боковая грань целиком
    return np.array(center)


def rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    points = np.asarray(points, dtype=float)
    return np.column_stack((c * points[:, 0] - s * points[:, 1],
                            s * points[:, 0] + c * points[:, 1]))


def find_marker(points, viewpoint, cfg, depth_range, along_range=(-0.8, 1.8)):
    """Центр короба среди точек в системе ряда (x вдоль ряда, y вглубь) или None."""
    if points is None or len(points) == 0:
        return None
    pts = np.asarray(points, dtype=float)
    sel = pts[(pts[:, 1] >= depth_range[0]) & (pts[:, 1] <= depth_range[1])
              & (pts[:, 0] >= along_range[0]) & (pts[:, 0] <= along_range[1])]
    for group in clusters(sel):
        if len(group) < cfg.marker_points:
            break
        # видимые грани короба: не длиннее его сторон и хотя бы одна не короче 6 см
        span = group.max(axis=0) - group.min(axis=0)
        if span[0] <= cfg.marker_size[0] + 0.05 and span[1] <= cfg.marker_size[1] + 0.05 \
                and span.max() >= 0.06:
            return box_center(group, viewpoint, cfg.marker_size)
    return None


def probe_blue(mask, marker, edge, step, cfg):
    """Доля синего в клетке через одну от короба (step = +-1 вдоль ряда) или None."""
    # всё в base_link: ряд идёт под углом edge.angle, вглубь — по нормали влево
    u = np.array([math.cos(edge.angle), math.sin(edge.angle)])
    n = np.array([-math.sin(edge.angle), math.cos(edge.angle)])
    along = float(marker @ u) + step * cfg.cell_pitch
    t = np.linspace(-cfg.probe_half, cfg.probe_half, 7)
    d = np.linspace(cfg.probe_depth[0], cfg.probe_depth[1], 7) + edge.distance
    tt, dd = np.meshgrid(t + along, d)
    pts = tt[..., None] * u + dd[..., None] * n
    hit, inside = sample(mask, pts[..., 0], pts[..., 1], cfg)
    if inside.sum() < cfg.probe_min_samples:
        return None
    return float(hit[inside].mean())


def row_end(mask, edge, cfg, step=0.02):
    """Дальний конец ряда клеток: метров вперёд вдоль края от base_link или None."""
    u = np.array([math.cos(edge.angle), math.sin(edge.angle)])
    n = np.array([-math.sin(edge.angle), math.cos(edge.angle)])
    along = np.arange(cfg.empty_range[0], cfg.empty_range[1] + 1e-9, step)
    depth = edge.distance + np.linspace(cfg.end_depth[0], cfg.end_depth[1], 7)
    aa, dd = np.meshgrid(along, depth, indexing='ij')
    pts = aa[..., None] * u + dd[..., None] * n
    hit, inside = sample(mask, pts[..., 0], pts[..., 1], cfg)
    seen = inside.sum(axis=1) >= 5
    share = hit.sum(axis=1) / np.maximum(inside.sum(axis=1), 1)
    blue = seen & (share >= cfg.blue_yes)
    clear = seen & (share <= cfg.blue_no)
    gap = max(1, int(round(cfg.end_gap / step)))
    run = max(1, int(round(cfg.end_run / step)))
    for i in range(gap, len(along) - gap + 1):
        if clear[i:i + gap].all() and seen[i - 2:i].all() and not clear[i - 2:i].all() \
                and blue[i - gap:i].sum() >= run:
            return float(along[i] - step / 2)
    return None


def runs(mask):
    """Сколько подряд True оканчивается в каждой точке строки (по первой оси)."""
    count = np.zeros(mask.shape, int)
    count[0] = mask[0]
    for i in range(1, len(mask)):
        count[i] = (count[i - 1] + 1) * mask[i]
    return count


def row_step(image, cfg, step=0.02):
    """Конец ряда по границе синей клетки и белого поля: (Edge, метров до конца) или None."""
    if cfg.blue_blur > 1:
        image = cv2.medianBlur(image, cfg.blue_blur)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    colour = chroma(image)
    floor = lane_floor(hsv, colour, cfg)[0]
    white = (hsv[..., 2] >= cfg.step_white * floor) & (hsv[..., 1] <= cfg.step_white_s)
    blue = (hsv[..., 0] >= cfg.blue_lower[0]) & (hsv[..., 0] <= cfg.blue_upper[0]) \
        & (colour >= cfg.step_chroma) & (hsv[..., 2] >= cfg.step_value * floor)
    along = np.arange(0.3, 1.6, step)
    left = np.arange(cfg.step_left[0], cfg.step_left[1] + 1e-9, 0.03)
    grid_a, grid_l = np.meshgrid(along, left, indexing='ij')
    is_white, inside = sample(white, grid_a, grid_l, cfg)
    is_blue, _ = sample(blue, grid_a, grid_l, cfg)
    # за границей не меньше 0.2 м белого, перед ней в 0.24 м не меньше 0.12 м синего
    ahead = runs((is_white & inside)[::-1])[::-1]
    before = np.cumsum(is_blue & inside, axis=0)
    points = []
    for j, y in enumerate(left):
        for i in range(6, len(along) - 10):
            if ahead[i, j] >= 10 and not is_white[i - 1, j] \
                    and before[i - 1, j] - before[max(0, i - 13), j] >= 6:
                points.append((y, along[i] - step / 2))
                break
    if len(points) < 5:
        return None
    y, x = np.array(points).T
    near = np.abs(x - np.median(x)) < 0.10
    if near.sum() < 5:
        return None
    slope, offset = np.polyfit(y[near], x[near], 1)
    if np.abs(x[near] - offset - slope * y[near]).max() > 0.05:
        return None
    # направление ряда и расстояние до него — по жёлтой ленте и пунктиру вдоль клеток
    yellow = (hsv[..., 0] >= cfg.step_yellow[0]) & (hsv[..., 0] <= cfg.step_yellow[1]) \
        & (hsv[..., 1] >= cfg.step_yellow[2]) & (hsv[..., 2] >= cfg.step_value * floor)
    rows = np.arange(0.40, 1.3, 0.03)
    lat = np.arange(0.15, 0.75, 0.01)
    grid_a, grid_l = np.meshgrid(rows, lat, indexing='ij')
    tape = sample(yellow, grid_a, grid_l, cfg)[0]
    found = tape.any(axis=1)
    if found.sum() < 7:
        return None
    f, y = rows[found], lat[np.argmax(tape[found], axis=1)]
    pairs = [(i, j) for i in range(len(f)) for j in range(i + 4, len(f))]
    if not pairs:
        return None
    lines = [((y[j] - y[i]) / (f[j] - f[i]), i) for i, j in pairs]
    votes = [(np.abs(y - y[i] - k * (f - f[i])) < 0.02).sum() for k, i in lines]
    k, i = lines[int(np.argmax(votes))]
    good = np.abs(y - y[i] - k * (f - f[i])) < 0.02
    if good.sum() < 7:
        return None
    k, y0 = np.polyfit(f[good], y[good], 1)
    angle = math.atan(k)
    # точка границы у самого ряда
    lateral = (y0 + k * offset + cfg.tape_gap) / (1 - k * slope)
    ahead_x = offset + slope * lateral
    c, s = math.cos(angle), math.sin(angle)
    return (Edge(distance=c * y0 + cfg.tape_gap, angle=angle, rows=int(good.sum())),
            c * ahead_x + s * lateral)


def cell_points(points, lo, hi, depth):
    """Сколько точек лидара (система ряда) в клетке lo..hi вдоль ряда на глубине depth."""
    if points is None or len(points) == 0:
        return 0
    pts = np.asarray(points, dtype=float)
    return int(np.count_nonzero((pts[:, 0] >= lo) & (pts[:, 0] <= hi)
                                & (pts[:, 1] >= depth[0]) & (pts[:, 1] <= depth[1])))


def default_log(text):
    print(f'[parking] {text}', flush=True)


class Parking(Station):
    """Клетка из двух, одна занята коробом; заезд передом, стоянка, выезд задом и разворот."""

    name = 'PARKING'
    Config = ParkingConfig

    def __init__(self, cfg, log=default_log):
        self.cfg = cfg
        self.log = log
        self.phase = None
        self.start_path = 0.0
        self.row_yaws = []
        # система ряда: x вдоль ряда по ходу, y вглубь клеток; поза робота в ней (счисление:
        # путь по одометрии, курс по гироскопу или одометрии), цели — от центра короба
        self.row_yaw = 0.0
        self.x = self.y = self.yaw = 0.0
        self.odom = None
        self.marker = None
        self.marker_count = 0
        # центр короба не измерен, а отсчитан от конца ряда: по лидару его не уточнять
        self.virtual = False
        self.side = 0
        self.hold_since = None
        self.mask = None
        self.last_edge = None
        self.start_count = 0
        self.votes = []
        # курс гироскопа минус курс одометрии: если гироскоп пропадёт, курс не скачет
        self.shift = 0.0
        # поиск по границе клетки и поля (step_white): метка последнего кадра и находки —
        # (путь до конца ряда, расстояние до ряда, курс ряда)
        self.stamp = None
        self.views = []
        # клетка уже менялась на соседнюю
        self.changed = False

    def see_step(self, obs):
        """Новая находка конца ряда в кадре: добавить в views; True, если она согласуется."""
        if obs.image is None or (self.stamp is not None and obs.image_stamp == self.stamp):
            return False
        self.stamp = obs.image_stamp
        found = row_step(obs.image, self.cfg)
        if found is None:
            return False
        edge, end = found
        if abs(edge.angle) > self.cfg.edge_angle or not 0.3 <= edge.distance <= 0.8 \
                or not 0.4 <= end <= self.cfg.step_start:
            return False
        view = (obs.path + end, edge.distance, self.course(obs) + edge.angle)
        self.views = [v for v in self.views if abs(v[0] - view[0]) < 0.15][-9:] + [view]
        return True

    def row(self, obs):
        """По находкам: метров до конца ряда, расстояние до ряда, угол ряда к роботу."""
        end = float(np.median([v[0] for v in self.views[-5:]])) - obs.path
        yaw = math.atan2(np.mean([math.sin(v[2]) for v in self.views]),
                         np.mean([math.cos(v[2]) for v in self.views]))
        return end, float(np.median([v[1] for v in self.views])), wrap(yaw - self.course(obs))

    def find_step(self, obs):
        """Ход станции до выбора клетки, когда ряд ищется по его дальнему концу."""
        cfg = self.cfg
        self.see_step(obs)
        end, distance, angle = self.row(obs)
        if end < 0.2 or obs.path - self.start_path > cfg.give_up_path:
            self.log('свободная клетка не найдена, еду дальше по полосе')
            return None
        if end > cfg.empty_decide or obs.scan_xy is None:
            return self.lane(obs)
        pts = rotate(obs.scan_xy, -angle)
        depth = (distance + cfg.cell_depth[0], distance + cfg.cell_depth[1])
        pitch, inset = cfg.cell_pitch, cfg.cell_inset
        near = cell_points(pts, end - 2 * pitch + inset, end - pitch - inset, depth)
        far = cell_points(pts, end - pitch + inset, end - inset, depth)
        busy_near, busy_far = near >= cfg.marker_points, far >= cfg.marker_points
        side = cfg.empty_side if busy_near == busy_far else (1 if busy_near else -1)
        self.votes = [v for v in self.votes if v == side] + [side]
        if len(self.votes) < cfg.decide_frames:
            return self.lane(obs)
        self.side = side
        self.virtual = True
        self.row_yaw = wrap(self.course(obs) + angle)
        self.x = self.y = 0.0
        self.yaw = -angle
        self.odom = (obs.x, obs.y)
        self.marker = np.array([self.step_marker(end), distance + cfg.marker_depth])
        self.log(f'конец ряда в {end:.2f} м, до клеток {distance:.2f} м, угол '
                 f'{math.degrees(angle):.0f}, точек лидара в клетках {near} и {far}; еду в '
                 + ('дальнюю' if side > 0 else 'ближнюю'))
        self.phase = APPROACH
        return self.on_approach(obs)

    def step_marker(self, end):
        """Условный короб в соседней клетке, если конец ряда в точке end вдоль ряда."""
        axis = end - self.cfg.cell_pitch * (0.5 if self.side > 0 else 1.5)
        return axis - self.side * self.cfg.cell_pitch

    def look(self, obs):
        if obs.image is None:
            return None
        self.mask = blue_mask(obs.image, self.cfg)
        return near_edge(self.mask, self.cfg)

    def course(self, obs):
        """Курс для манёвров: по гироскопу (одометрия занижает развороты на месте)."""
        if obs.gyro_yaw is None:
            return obs.yaw + self.shift
        self.shift = obs.gyro_yaw - obs.yaw
        return obs.gyro_yaw

    def should_start(self, obs):
        if self.cfg.step_white > 0:
            if not self.see_step(obs) or len(self.views) < self.cfg.start_frames:
                return False
            self.phase = FIND
            self.start_path = obs.path
            self.votes = []
            end, distance, angle = self.row(obs)
            self.log(f'ряд клеток слева: до конца {end:.2f} м, до клеток {distance:.2f} м, '
                     f'угол {math.degrees(angle):.0f}')
            return True
        edge = self.look(obs)
        lo, hi = self.cfg.edge_distance
        ok = edge is not None and lo <= edge.distance <= hi \
            and abs(edge.angle) <= self.cfg.edge_angle
        if ok:
            # перед краем не клетки (прямая по краю ряда, а не через него), и клетки прилегают
            # к полосе: остров перед ними — это не та прямая
            blue = gap_light(self.mask, edge, self.cfg)
            ok = blue is not None and blue <= self.cfg.gap_blue \
                and not island_before(obs.image, edge, self.cfg)
        if not ok:
            self.start_count = 0
            return False
        self.start_count += 1
        if self.start_count < self.cfg.start_frames:
            return False
        self.phase = FIND
        self.start_path = obs.path
        self.row_yaws = [self.course(obs) + edge.angle]
        self.last_edge = edge
        self.votes = []
        self.log(f'ряд клеток слева: {edge.distance:.2f} м, угол {math.degrees(edge.angle):.1f}')
        return True

    def pose(self, obs):
        """Обновлённая поза робота в системе ряда (x, y, курс)."""
        yaw = wrap(self.course(obs) - self.row_yaw)
        if self.odom is not None:
            # путь со знаком — вдоль курса самой одометрии, направление — по новому курсу
            dx, dy = obs.x - self.odom[0], obs.y - self.odom[1]
            ds = dx * math.cos(obs.yaw) + dy * math.sin(obs.yaw)
            mid = self.yaw + wrap(yaw - self.yaw) / 2
            self.x += ds * math.cos(mid)
            self.y += ds * math.sin(mid)
        self.yaw = yaw
        self.odom = (obs.x, obs.y)
        return self.x, self.y, self.yaw

    def step(self, obs):
        handler = getattr(self, 'on_' + self.phase.lower())
        return handler(obs)

    def lane(self, obs):
        if obs.lane_linear <= 0.0:
            return 0.0, obs.lane_angular
        return obs.lane_linear, obs.lane_angular

    def on_find(self, obs):
        if self.cfg.step_white > 0:
            return self.find_step(obs)
        if obs.path - self.start_path > self.cfg.give_up_path:
            self.log('короб или свободная клетка не найдены, еду дальше по полосе')
            return None
        edge = self.look(obs)
        if edge is not None:
            self.row_yaws.append(self.course(obs) + edge.angle)
            self.last_edge = edge
        edge = self.last_edge
        if edge is None or self.mask is None:
            return self.lane(obs)
        # точки лидара в системе ряда с началом в base_link
        view = rotate([[self.cfg.lidar_x, 0.0]], -edge.angle)[0]
        pts = rotate(obs.scan_xy, -edge.angle) if obs.scan_xy is not None else None
        depth = edge.distance + self.cfg.marker_depth
        tol = self.cfg.marker_tolerance
        center = find_marker(pts, view, self.cfg, (depth - tol, depth + tol))
        share = None
        if center is not None and center[0] <= self.cfg.decide_ahead:
            marker = rotate([center], edge.angle)[0]
            share = probe_blue(self.mask, marker, edge, +1, self.cfg)
        virtual = False
        if share is None or self.cfg.blue_no < share < self.cfg.blue_yes:
            # короб не найден: клетки по концу ряда (если разрешено); у конца ряда край
            # клеток уже не виден, берётся последний найденный
            choice = self.empty_choice(pts, edge)
            if choice is None:
                self.votes = []
                return self.lane(obs)
            side, center, note = choice
            marker = rotate([center], edge.angle)[0]
            virtual = True
        else:
            # синий через клетку впереди -> короб в первой (левой) клетке, свободна следующая
            side = 1 if share >= self.cfg.blue_yes else -1
            note = f'синего за ним {share:.2f}'
        # решение — только если несколько кадров подряд согласны
        if self.votes and (self.votes[-1][0] != side or self.votes[-1][2] != virtual
                           or np.hypot(*(self.votes[-1][1] - center)) > 0.05):
            self.votes = []
        self.votes.append((side, center, virtual))
        if len(self.votes) < self.cfg.decide_frames:
            return self.lane(obs)
        self.side = side
        self.virtual = virtual
        self.row_yaw = math.atan2(np.mean(np.sin(self.row_yaws[-10:])),
                                  np.mean(np.cos(self.row_yaws[-10:])))
        self.x = self.y = 0.0
        self.yaw = wrap(self.course(obs) - self.row_yaw)
        self.odom = (obs.x, obs.y)
        self.marker = rotate([marker], self.yaw)[0]
        self.marker_count = 1
        cell = 'правая' if self.side > 0 else 'левая'
        what = 'короба нет, отсчёт от конца ряда' if virtual else 'короб'
        self.log(f'{what}: {self.marker[0]:+.2f} вдоль ряда, {self.marker[1]:.2f} вглубь; '
                 f'{note}; свободна {cell} клетка')
        self.phase = APPROACH
        return self.on_approach(obs)

    def empty_choice(self, pts, edge):
        """Клетка без короба: (сторона, условный центр короба в системе ряда, запись) или None."""
        cfg = self.cfg
        if cfg.empty_decide <= 0:
            return None
        end = row_end(self.mask, edge, cfg)
        if end is None or end > cfg.empty_decide:
            return None
        depth = (edge.distance + cfg.cell_depth[0], edge.distance + cfg.cell_depth[1])
        pitch, inset = cfg.cell_pitch, cfg.cell_inset
        near = cell_points(pts, end - 2 * pitch + inset, end - pitch - inset, depth)
        far = cell_points(pts, end - pitch + inset, end - inset, depth)
        busy_near, busy_far = near >= cfg.marker_points, far >= cfg.marker_points
        if busy_near and busy_far:
            return None
        side = cfg.empty_side if not (busy_near or busy_far) else (1 if busy_near else -1)
        # условный короб — в соседней клетке: так цели считаются как от настоящего
        axis = end - pitch / 2 if side > 0 else end - 1.5 * pitch
        center = np.array([axis - side * pitch, edge.distance + cfg.marker_depth])
        return side, center, f'конец ряда в {end:.2f} м, точек лидара в клетках {near} и {far}'

    def refine(self, obs, x, y, yaw):
        """Уточнить центр короба по лидару, пока робот почти не вращается."""
        if self.virtual or obs.scan_xy is None or len(obs.scan_xy) == 0:
            return
        pts = rotate(obs.scan_xy, yaw) + (x, y)
        view = rotate([[self.cfg.lidar_x, 0.0]], yaw)[0] + (x, y)
        near = np.hypot(*(pts - self.marker).T) < 0.25
        if near.sum() < self.cfg.marker_points:
            return
        center = box_center(pts[near], view, self.cfg.marker_size)
        if np.hypot(*(center - self.marker)) > 0.1:
            return
        self.marker_count += 1
        self.marker = self.marker + (center - self.marker) / min(self.marker_count, 20)

    def targets(self):
        """Ось свободной клетки вдоль ряда, глубина base_link при стоянке и середина полосы."""
        return (self.marker[0] + self.side * self.cfg.cell_pitch,
                self.marker[1] + self.cfg.park_offset,
                self.marker[1] - self.cfg.lane_depth)

    def drive(self, error, limit):
        """Скорость к цели на расстоянии error (со знаком) с ограничением и минимумом."""
        v = clamp(self.cfg.k_distance * error, limit)
        return math.copysign(max(abs(v), self.cfg.min_speed), v)

    def heading(self, yaw, target):
        return clamp(self.cfg.k_heading * wrap(target - yaw), self.cfg.turn_rate)

    def turn(self, yaw, target, next_phase):
        err = wrap(target - yaw)
        if abs(err) < self.cfg.yaw_tolerance:
            self.phase = next_phase
            return 0.0, 0.0
        w = clamp(self.cfg.k_heading * err, self.cfg.turn_rate)
        return 0.0, math.copysign(max(abs(w), self.cfg.min_turn), w)

    def on_approach(self, obs):
        x, y, yaw = self.pose(obs)
        self.refine(obs, x, y, yaw)
        if self.cfg.step_white > 0 and self.see_step(obs):
            # чем ближе конец ряда, тем точнее он виден
            along = x + (self.views[-1][0] - obs.path) * math.cos(yaw)
            self.marker[0] += 0.3 * (self.step_marker(along) - self.marker[0])
        axis, _, lane = self.targets()
        err = axis - x
        if abs(err) < self.cfg.position_tolerance:
            self.phase = TURN_IN
            return 0.0, 0.0
        v = self.drive(err, self.cfg.drive_speed)
        # держать середину полосы; задним ходом знак поправки обратный
        target = clamp(-math.copysign(self.cfg.k_lateral, v) * (y - lane), 0.3)
        return v, self.heading(yaw, target)

    def on_turn_in(self, obs):
        x, y, yaw = self.pose(obs)
        command = self.turn(yaw, math.pi / 2, ENTER)
        if self.phase == ENTER and self.cfg.step_white > 0 and not self.changed \
                and self.taken(obs, x, y, yaw):
            # издалека клетка казалась свободной, а вблизи в ней что-то стоит: в соседнюю
            axis = self.targets()[0]
            self.changed = True
            self.side = -self.side
            self.marker[0] = axis
            self.views = []
            self.log('в клетке что-то стоит, еду в соседнюю')
            self.phase = TURN_BACK
        return command

    def taken(self, obs, x, y, yaw):
        """Видит ли лидар предмет в клетке, перед которой стоит робот."""
        if obs.scan_xy is None or len(obs.scan_xy) == 0:
            return False
        cfg = self.cfg
        axis, _, _ = self.targets()
        pts = rotate(obs.scan_xy, yaw) + (x, y)
        front = self.marker[1] - cfg.marker_depth
        half = cfg.cell_pitch / 2 - 0.06
        return cell_points(pts, axis - half, axis + half,
                           (front + 0.05, front + cfg.cell_depth[1])) >= cfg.marker_points

    def on_turn_back(self, obs):
        return self.turn(self.pose(obs)[2], 0.0, APPROACH)

    def on_hold(self, obs):
        self.pose(obs)
        if abs(obs.speed) >= self.cfg.still_speed:
            self.hold_since = None
        elif self.hold_since is None:
            self.hold_since = obs.now
        elif obs.now - self.hold_since >= self.cfg.hold_time:
            self.phase = EXIT
        return 0.0, 0.0

    def on_enter(self, obs):
        x, y, yaw = self.pose(obs)
        self.refine(obs, x, y, yaw)
        axis, depth, _ = self.targets()
        err = depth - y
        if err < self.cfg.position_tolerance:
            self.phase = HOLD
            self.hold_since = None
            self.log(f'стоянка: ось клетки {x - axis:+.3f}, глубина {y:.3f} (цель {depth:.3f}), '
                     f'курс {math.degrees(yaw):.1f}')
            return 0.0, 0.0
        target = math.pi / 2 + clamp(self.cfg.k_lateral * (x - axis), 0.3)
        return self.drive(err, self.cfg.drive_speed), self.heading(yaw, target)

    def on_exit(self, obs):
        x, y, yaw = self.pose(obs)
        axis, _, lane = self.targets()
        err = y - lane
        if err < self.cfg.position_tolerance:
            self.phase = TURN_OUT
            return 0.0, 0.0
        target = math.pi / 2 - clamp(self.cfg.k_lateral * (x - axis), 0.3)
        return -self.drive(err, self.cfg.drive_speed), self.heading(yaw, target)

    def on_turn_out(self, obs):
        command = self.turn(self.pose(obs)[2], 0.0, None)
        if self.phase is None:
            self.log('выехал на полосу')
            return None
        return command
