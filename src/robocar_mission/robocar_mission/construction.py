"""Станция «Стройка» без ROS: объезд трёх блоков змейкой по лидару."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from robocar_mission.mission import Station

# пределы робота с запасом: скачок одометрии больше них — не движение, а сброс
MAX_SPEED = 0.8
MAX_TURN = 2.5

# Система координат стройки: начало на оси полосы напротив первого блока,
# x по ходу движения, y влево. Блоки стоят в x = 0, шаг, 2 шага попеременно
# слева и справа от оси; side = +1, если первый блок слева.


@dataclass(frozen=True)
class ConstructionConfig:
    # расстановка по регламенту: шаг блоков вдоль полосы, смещение центра от оси, размеры
    block_spacing: float = 0.49
    block_offset: float = 0.188
    block_length: float = 0.085
    block_width: float = 0.18
    # полуширина робота по колёсам
    robot_half_width: float = 0.108
    # змейка оси колёс: амплитуда, сдвиг вершин относительно центров блоков
    amplitude: float = 0.15
    phase: float = -0.02
    # заход на свободную сторону первого блока начинается от позы, в которой станция
    # включилась (если она неизвестна — за entry_length до первой вершины), но не ближе
    # min_entry: чем раньше робот отворачивает, тем дальше первый блок от коридора защиты
    entry_length: float = 0.60
    min_entry: float = 0.25
    # после третьего блока плавный возврат на ось за exit_length и exit_settle по оси,
    # чтобы робот отдал управление без вращения
    exit_length: float = 0.45
    exit_settle: float = 0.02
    speed: float = 0.10
    min_speed: float = 0.03
    # привод: предел угловой скорости и углового ускорения (runtime r6 разгоняет поворот
    # не быстрее 0.75 рад/с^2). Траектории отдаётся доля path_share этих пределов —
    # там, где её кривизна требует большего, робот едет медленнее; остальное — на
    # исправление ошибок
    max_angular: float = 1.0
    angular_accel: float = 0.75
    path_share: float = 0.6
    # запаздывание привода, с: команда считается для позы, где робот будет через turn_lag
    # при измеренных скоростях
    turn_lag: float = 0.2
    heading_gain: float = 3.0
    # на каком расстоянии вдоль пути гасится боковая ошибка и предел угла выхода на путь
    lookahead: float = 0.12
    max_approach: float = 0.7
    # станция включается, когда до первого блока по оси от min_start до start_distance
    start_distance: float = 0.80
    min_start_distance: float = 0.25
    max_start_offset: float = 0.30
    max_start_heading: float = 1.0
    # на скольких сканах подряд должна найтись одна и та же расстановка
    confirm_scans: int = 2
    # сколько ещё ехать прямо после выхода, если регулятор не видит полосу
    release_extra: float = 0.15
    # лидар относительно оси колёс; дальности сглаживаются медианой по median_window
    # соседним лучам (шум падает примерно вдвое, края блоков остаются на месте)
    lidar_x: float = -0.130
    median_window: int = 7
    # поиск блоков в скане
    max_range: float = 1.8
    cluster_gap: float = 0.06
    max_cluster_size: float = 0.26
    min_cluster_points: int = 3
    pair_tolerance: float = 0.12
    # подгонка: допуск точки до грани блока, сколько точек и какой разброс считать удачей
    fit_gate: float = 0.05
    inlier_distance: float = 0.03
    min_points: int = 12
    min_block_points: int = 4
    max_rms: float = 0.02
    # в полосе шириной 2 * lane_half_width допустимая доля точек мимо блоков
    lane_half_width: float = 0.36
    max_stray_fraction: float = 0.15
    # выбор между гипотезами: доля точек от лучшей и во сколько раз соперник должен быть хуже
    count_share: float = 0.85
    rival_ratio: float = 1.5
    # сопровождение: вес точек блока падает с расстоянием вдоль полосы от точки
    # focus_ahead впереди оси колёс (масштаб focus_length), но не ниже far_weight
    focus_ahead: float = 0.15
    focus_length: float = 0.35
    far_weight: float = 0.05
    track_rms: float = 0.02
    # доля поправки лидара, принимаемая за один скан
    fit_gain: float = 0.5
    # сколько можно проехать без поправки по лидару, прежде чем вернуть управление
    max_blind_path: float = 0.35

    def validate(self):
        positive = (self.block_spacing, self.block_offset, self.block_length, self.block_width,
                    self.robot_half_width, self.amplitude, self.entry_length, self.exit_length,
                    self.min_entry, self.speed, self.min_speed, self.max_angular, self.angular_accel,
                    self.heading_gain, self.lookahead,
                    self.max_approach, self.start_distance, self.max_start_offset,
                    self.max_start_heading,
                    self.max_range, self.cluster_gap, self.max_cluster_size, self.fit_gate,
                    self.inlier_distance, self.max_rms, self.lane_half_width, self.focus_length,
                    self.track_rms, self.max_blind_path)
        if not all(math.isfinite(v) and v > 0 for v in positive):
            raise ValueError('размеры, скорости и допуски стройки должны быть положительными')
        if not 0 <= self.min_start_distance < self.start_distance:
            raise ValueError('min_start_distance вне [0, start_distance)')
        if min(self.release_extra, self.exit_settle, self.far_weight, self.turn_lag) < 0 \
                or not math.isfinite(self.focus_ahead) or not 0 < self.fit_gain <= 1:
            raise ValueError('release_extra, exit_settle, far_weight, turn_lag >= 0, '
                             'fit_gain в (0, 1]')
        if self.entry_length < self.min_entry:
            raise ValueError('entry_length должен быть не меньше min_entry')
        if not 0 < self.path_share < 1 or self.min_speed > self.speed:
            raise ValueError('path_share вне (0, 1) или min_speed больше speed')
        if self.median_window < 1 or self.median_window % 2 == 0:
            raise ValueError('median_window должен быть нечётным и не меньше 1')
        if not 0 <= self.max_stray_fraction < 1 or not 0 < self.count_share <= 1:
            raise ValueError('max_stray_fraction вне [0, 1) или count_share вне (0, 1]')
        if not self.rival_ratio >= 1:
            raise ValueError('rival_ratio должен быть не меньше 1')
        if min(self.min_cluster_points, self.min_points, self.min_block_points,
               self.confirm_scans) < 1:
            raise ValueError('число точек и сканов должно быть не меньше 1')
        # на вершине змейки робот должен проходить мимо внутренней грани блока
        if self.amplitude <= self.block_width / 2 - self.block_offset + self.robot_half_width:
            raise ValueError('amplitude слишком мала: корпус заденет блок')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def block_centers(side, cfg):
    """Центры трёх блоков в системе стройки, массив (3, 2)."""
    return np.array([(i * cfg.block_spacing, side * cfg.block_offset * (-1) ** i)
                     for i in range(3)])


def to_frame(points, pose):
    """Точки из base_link в систему стройки для позы робота (x, y, th)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack((pose[0] + c * points[:, 0] - s * points[:, 1],
                            pose[1] + s * points[:, 0] + c * points[:, 1]))


def block_distance(points, side, cfg):
    """Расстояние со знаком от точек до ближайшего блока (внутри < 0) и номер блока."""
    half = np.array((cfg.block_length / 2, cfg.block_width / 2))
    d = np.abs(points[:, None, :] - block_centers(side, cfg)[None, :, :]) - half
    outside = np.hypot(np.maximum(d[..., 0], 0.0), np.maximum(d[..., 1], 0.0))
    signed = outside + np.minimum(np.maximum(d[..., 0], d[..., 1]), 0.0)
    index = np.argmin(np.abs(signed), axis=1)
    return signed[np.arange(len(points)), index], index


def smooth_scan(scan_xy, cfg):
    """Скан с дальностями, сглаженными медианой по соседним лучам."""
    if scan_xy is None or cfg.median_window < 3 or len(scan_xy) < cfg.median_window:
        return scan_xy
    dx, dy = scan_xy[:, 0] - cfg.lidar_x, scan_xy[:, 1]
    r = np.hypot(dx, dy)
    half = cfg.median_window // 2
    # скан замкнут по кругу, поэтому соседи первого луча — последние
    median = np.median([np.roll(r, k) for k in range(-half, half + 1)], axis=0)
    scale = median / np.maximum(r, 1e-9)
    return np.column_stack((cfg.lidar_x + dx * scale, dy * scale))


def split_clusters(scan_xy, cfg):
    """Группы соседних точек скана размером с блок (скан упорядочен по углу)."""
    if scan_xy is None or len(scan_xy) == 0:
        return []
    near = scan_xy[np.hypot(scan_xy[:, 0], scan_xy[:, 1]) <= cfg.max_range]
    if len(near) == 0:
        return []
    gaps = np.hypot(*(near[1:] - near[:-1]).T) > cfg.cluster_gap
    groups = np.split(near, np.nonzero(gaps)[0] + 1)
    # скан замкнут по кругу: первая и последняя группы могут быть одним объектом
    if len(groups) > 1 and np.hypot(*(groups[0][0] - groups[-1][-1])) <= cfg.cluster_gap:
        groups[0] = np.vstack((groups.pop(), groups[0]))
    result = []
    for g in groups:
        size = np.hypot(*(g.max(axis=0) - g.min(axis=0)))
        if len(g) >= cfg.min_cluster_points and size <= cfg.max_cluster_size:
            result.append(g)
    return result


def fit_pose(points, pose, side, cfg, gate=None, iterations=6, local=False):
    """Уточнить позу робота в системе стройки по точкам лидара на гранях блоков."""
    # Гаусс — Ньютон по (x, y, th): невязка — расстояние точки до ближайшего блока,
    # точки дальше gate от блоков не участвуют. При local точки ближнего блока весят
    # больше: если блоки стоят не точно по разметке, поза нужна относительно того,
    # который робот объезжает сейчас. Возвращает (поза, число точек, разброс).
    gate = cfg.fit_gate if gate is None else gate
    pose = np.array(pose, dtype=float)
    count, rms = 0, math.inf
    for _ in range(iterations):
        r, index = block_distance(to_frame(points, pose), side, cfg)
        use = np.abs(r) < gate
        count = int(use.sum())
        if count < 3:
            return tuple(pose), count, math.inf
        weight = np.ones(count)
        if local:
            ahead = cfg.block_spacing * index[use] - (pose[0] + cfg.focus_ahead)
            weight = cfg.far_weight + np.exp(-(ahead / cfg.focus_length) ** 2)
        rms = float(np.sqrt(np.sum(weight * r[use] ** 2) / weight.sum()))
        jac = np.empty((count, 3))
        for k in range(3):
            shifted = pose.copy()
            shifted[k] += 1e-4
            rk, _ = block_distance(to_frame(points[use], shifted), side, cfg)
            jac[:, k] = (rk - r[use]) / 1e-4
        # небольшое демпфирование: по одной грани поза вдоль неё не определяется
        normal = jac.T @ (weight[:, None] * jac) + 1e-3 * weight.sum() * np.eye(3)
        pose = pose - np.linalg.solve(normal, jac.T @ (weight * r[use]))
    pose[2] = wrap(pose[2])
    return tuple(pose), count, rms


def find_blocks(scan_xy, cfg):
    """Найти расстановку блоков в скане: (поза робота, side) или None."""
    # Гипотезы строятся по парам групп точек на расстоянии первого и второго блоков
    # для обеих сторон, каждая уточняется подгонкой. Годится гипотеза, где робот
    # перед первым блоком и смотрит вдоль полосы, на первом и втором блоках
    # достаточно точек и в полосе нет точек, не лёгших на блоки.
    clusters = split_clusters(scan_xy, cfg)
    if len(clusters) < 2:
        return None
    points = np.vstack(clusters)
    centers = [c.mean(axis=0) for c in clusters]
    pair = math.hypot(cfg.block_spacing, 2 * cfg.block_offset)
    slant = math.atan2(2 * cfg.block_offset, cfg.block_spacing)
    found = []
    for i, first in enumerate(centers):
        for j, second in enumerate(centers):
            delta = second - first
            if i == j or abs(math.hypot(*delta) - pair) > cfg.pair_tolerance:
                continue
            for side in (1, -1):
                # ось полосы в base_link: второй блок смещён от первого на -side * slant
                th = -(math.atan2(delta[1], delta[0]) + side * slant)
                if abs(wrap(th)) > cfg.max_start_heading + 0.3:
                    continue
                c, s = math.cos(th), math.sin(th)
                guess = (-(c * first[0] - s * first[1]) - cfg.block_length / 2,
                         side * cfg.block_offset - (s * first[0] + c * first[1]), th)
                pose, _, _ = fit_pose(points, guess, side, cfg, gate=2 * cfg.fit_gate)
                pose, _, _ = fit_pose(points, pose, side, cfg, iterations=3)
                if pose[0] > 0 or abs(pose[2]) > cfg.max_start_heading:
                    continue
                local = to_frame(points, pose)
                r, index = block_distance(local, side, cfg)
                good = np.abs(r) < cfg.inlier_distance
                per_block = np.bincount(index[good], minlength=3)
                if good.sum() < cfg.min_points or per_block[:2].min() < cfg.min_block_points:
                    continue
                rms = float(np.sqrt(np.mean(r[good] ** 2)))
                # полоса от робота до конца стройки
                in_lane = (np.abs(local[:, 1]) < cfg.lane_half_width) \
                    & (local[:, 0] > pose[0]) & (local[:, 0] < 2 * cfg.block_spacing + 0.15)
                stray = int((in_lane & ~good).sum())
                if rms > cfg.max_rms or stray > cfg.max_stray_fraction * good.sum():
                    continue
                found.append((rms, int(good.sum()), pose, side))
    if not found:
        return None
    # среди гипотез, объяснивших почти столько же точек, что и лучшая, берётся самая точная;
    # если гипотеза с другой стороной почти так же хороша — ждать следующего скана
    most = max(item[1] for item in found)
    found = sorted(item for item in found if item[1] >= cfg.count_share * most)
    rms, _, pose, side = found[0]
    if any(item[3] != side and item[0] < cfg.rival_ratio * rms for item in found[1:]):
        return None
    return pose, side


def quintic(t, length, begin, end):
    """Полином 5-й степени между (y, y', y'') в начале и в конце: y, y', y'' в точке t."""
    # t от 0 до 1 вдоль участка длиной length; производные по x
    c0, c1, c2 = begin[0], begin[1] * length, begin[2] * length ** 2 / 2
    h = end[0] - c0 - c1 - c2
    v = end[1] * length - c1 - 2 * c2
    a = end[2] * length ** 2 - 2 * c2
    c3, c4, c5 = 10 * h - 4 * v + a / 2, -15 * h + 7 * v - a, 6 * h - 3 * v + a / 2
    y = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5))))
    dy = c1 + t * (2 * c2 + t * (3 * c3 + t * (4 * c4 + t * 5 * c5)))
    ddy = 2 * c2 + t * (6 * c3 + t * (12 * c4 + t * 20 * c5))
    return y, dy / length, ddy / length ** 2


def path(x, side, cfg, entry=None):
    """Траектория оси колёс в точке x: боковое смещение, курс и кривизна."""
    # заход от точки entry = (x, y, наклон) к свободной стороне первого блока, косинусоида
    # между блоками (вершины напротив блоков) и возврат на ось после третьего. Заход и
    # возврат — полиномы, у которых на стыках совпадают смещение, наклон и кривизна:
    # угловая скорость по траектории нигде не меняется скачком
    a = -side * cfg.amplitude
    k = math.pi / cfg.block_spacing
    start = cfg.phase
    end = cfg.phase + 2 * cfg.block_spacing
    x0, y0, slope0 = entry if entry is not None else (start - cfg.entry_length, 0.0, 0.0)
    x0 = min(x0, start - cfg.min_entry)
    vertex = (a, 0.0, -a * k * k)
    if start <= x <= end:
        u = k * (x - start)
        y, dy, ddy = a * math.cos(u), -a * k * math.sin(u), -a * k * k * math.cos(u)
    elif x0 < x < start:
        y, dy, ddy = quintic((x - x0) / (start - x0), start - x0, (y0, slope0, 0.0), vertex)
    elif x <= x0:
        y, dy, ddy = y0 + slope0 * (x - x0), slope0, 0.0
    elif end < x < end + cfg.exit_length:
        y, dy, ddy = quintic((x - end) / cfg.exit_length, cfg.exit_length, vertex,
                             (0.0, 0.0, 0.0))
    else:
        y, dy, ddy = 0.0, 0.0, 0.0
    return y, math.atan(dy), ddy / (1 + dy * dy) ** 1.5


def speed_limit(x, side, cfg, entry=None, step=0.02):
    """Скорость в точке x, при которой привод успевает поворачивать по траектории."""
    # угловая скорость v * кривизна и угловое ускорение v^2 * (изменение кривизны на метр
    # пути) не должны превышать долю path_share пределов привода; смотрим и на step вперёд
    turn = cfg.path_share * cfg.max_angular
    accel = cfg.path_share * cfg.angular_accel
    _, heading, curvature = path(x, side, cfg, entry)
    limit = cfg.speed
    for i in (1, 2, 3):
        _, next_heading, ahead = path(x + i * step, side, cfg, entry)
        change = abs(ahead - curvature) * math.cos(heading) / step
        if abs(curvature) * limit > turn:
            limit = turn / abs(curvature)
        if change * limit * limit > accel:
            limit = math.sqrt(accel / change)
        heading, curvature = next_heading, ahead
    return max(limit, cfg.min_speed)


def predict(pose, speed, rate, lag):
    """Поза через lag секунд при постоянных линейной и угловой скоростях."""
    x, y, th = pose
    mid = th + rate * lag / 2
    return (x + speed * lag * math.cos(mid), y + speed * lag * math.sin(mid), th + rate * lag)


def steer(pose, side, cfg, speed=None, rate=0.0, entry=None):
    """Команда (linear, angular) для движения по траектории из позы (x, y, th)."""
    # speed и rate — измеренные линейная и угловая скорости (None — speed из настроек).
    # Команда дойдёт до колёс с запаздыванием, поэтому считается для позы, в которой
    # робот тогда окажется
    moving = cfg.speed if speed is None else max(speed, 0.0)
    x, y, th = predict(pose, moving, rate, cfg.turn_lag)
    y_ref, th_ref, curvature = path(x, side, cfg, entry)
    cross = (y - y_ref) * math.cos(th_ref)
    approach = math.atan(cross / cfg.lookahead)
    approach = max(-cfg.max_approach, min(cfg.max_approach, approach))
    error = wrap(th_ref - approach - th)
    # при большой ошибке курса сначала доворот, потом ход
    linear = speed_limit(x, side, cfg, entry) * max(0.3, math.cos(error))
    # исправление ошибки курса: привод набирает угловую скорость не быстрее angular_accel,
    # поэтому при большой ошибке скорость доворота такая, чтобы успеть её погасить
    # (v = sqrt(2 * a * ошибка)), иначе курс проскакивает и начинаются колебания
    spare = (1 - cfg.path_share) * cfg.angular_accel
    fix = min(cfg.heading_gain * abs(error), math.sqrt(2 * spare * abs(error)))
    angular = max(moving, linear) * curvature + math.copysign(fix, error)
    return linear, max(-cfg.max_angular, min(cfg.max_angular, angular))


class Construction(Station):
    """Объезд блоков: поза относительно блоков по лидару, между сканами — одометрия."""

    name = 'CONSTRUCTION'
    Config = ConstructionConfig

    def __init__(self, cfg=None):
        self.cfg = cfg if cfg is not None else ConstructionConfig()
        self.cfg.validate()
        self.side = 0
        self.seen = 0
        # переход из одометрии в систему стройки: поворот и сдвиг
        self.turn = 0.0
        self.shift = (0.0, 0.0)
        # начало захода: (x, y, наклон) в системе стройки в момент включения станции
        self.entry = None
        self.history = deque(maxlen=40)
        self.last_scan = None
        # путь, пройденный без поправки по лидару
        self.blind = 0.0

    def odom_at(self, stamp):
        """Одометрия (x, y, yaw) на момент stamp по истории шагов."""
        items = list(self.history)
        for older, newer in zip(items, items[1:]):
            if older[0] <= stamp <= newer[0] and newer[0] > older[0]:
                k = (stamp - older[0]) / (newer[0] - older[0])
                return (older[1] + k * (newer[1] - older[1]),
                        older[2] + k * (newer[2] - older[2]),
                        older[3] + k * wrap(newer[3] - older[3]))
        nearest = min(items, key=lambda item: abs(item[0] - stamp))
        return nearest[1:]

    def from_odom(self, x, y, yaw):
        c, s = math.cos(self.turn), math.sin(self.turn)
        return (self.shift[0] + c * x - s * y, self.shift[1] + s * x + c * y,
                wrap(yaw + self.turn))

    def anchor(self, odom, pose):
        """Привязать систему стройки: одометрии odom соответствует поза pose."""
        self.turn = wrap(pose[2] - odom[2])
        c, s = math.cos(self.turn), math.sin(self.turn)
        self.shift = (pose[0] - (c * odom[0] - s * odom[1]),
                      pose[1] - (s * odom[0] + c * odom[1]))

    def new_scan(self, obs):
        """Запомнить одометрию шага; True, если пришёл новый скан."""
        if self.history:
            last = self.history[-1]
            dt = max(obs.now - last[0], 0.0)
            moved = math.hypot(obs.x - last[1], obs.y - last[2])
            turned = abs(wrap(obs.yaw - last[3]))
            if moved > 0.05 + MAX_SPEED * dt or turned > 0.2 + MAX_TURN * dt:
                # одометрия прыгнула (пришло первое сообщение или её сбросили):
                # привязка переносится так, чтобы поза в системе стройки не изменилась
                pose = self.from_odom(*last[1:])
                self.history.clear()
                self.anchor((obs.x, obs.y, obs.yaw), pose)
            else:
                self.blind += moved
        self.history.append((obs.now, obs.x, obs.y, obs.yaw))
        if obs.scan_xy is None or obs.scan_stamp is None or obs.scan_stamp == self.last_scan:
            return False
        self.last_scan = obs.scan_stamp
        return True

    def should_start(self, obs):
        if not self.new_scan(obs):
            return False
        found = find_blocks(smooth_scan(obs.scan_xy, self.cfg), self.cfg)
        if found is None:
            self.seen = 0
            return False
        pose, side = found
        # расстановка должна подтвердиться на нескольких сканах подряд
        self.seen = self.seen + 1 if side == self.side else 1
        self.side = side
        cfg = self.cfg
        if self.seen < cfg.confirm_scans \
                or not -cfg.start_distance <= pose[0] <= -cfg.min_start_distance \
                or abs(pose[1]) > cfg.max_start_offset or abs(pose[2]) > cfg.max_start_heading:
            return False
        self.anchor(self.odom_at(obs.scan_stamp), pose)
        self.blind = 0.0
        # заход начинается там, где робот сейчас, и с его курсом
        x, y, th = self.from_odom(obs.x, obs.y, obs.yaw)
        self.entry = (x, y, math.tan(max(-0.6, min(0.6, th))))
        return True

    def correct(self, obs):
        """Поправить привязку по новому скану."""
        cfg = self.cfg
        scan = smooth_scan(obs.scan_xy, cfg)
        near = scan[np.hypot(scan[:, 0], scan[:, 1]) <= cfg.max_range]
        if len(near) < cfg.min_block_points:
            return
        odom = self.odom_at(obs.scan_stamp)
        guess = self.from_odom(*odom)
        pose, count, rms = fit_pose(near, guess, self.side, cfg, local=True)
        if count < cfg.min_block_points or rms > cfg.track_rms:
            return
        self.blind = 0.0
        g = cfg.fit_gain
        self.anchor(odom, (guess[0] + g * (pose[0] - guess[0]),
                           guess[1] + g * (pose[1] - guess[1]),
                           guess[2] + g * wrap(pose[2] - guess[2])))

    def step(self, obs):
        if self.new_scan(obs):
            self.correct(obs)
        pose = self.from_odom(obs.x, obs.y, obs.yaw)
        cfg = self.cfg
        # блоки давно не находятся там, где должны быть: поза потеряна, вслепую не ехать
        if self.blind > cfg.max_blind_path:
            return None
        done = cfg.phase + 2 * cfg.block_spacing + cfg.exit_length + cfg.exit_settle
        # после выхода управление возвращается регулятору, когда он видит полосу
        if pose[0] >= done and (obs.lane_error is not None
                                or pose[0] >= done + cfg.release_extra):
            return None
        return steer(pose, self.side, cfg, obs.speed, obs.yaw_rate, self.entry)
