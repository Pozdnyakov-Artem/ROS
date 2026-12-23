from dataclasses import replace
import math

import numpy as np
import pytest
from robocar_mission import construction, mission
from robocar_mission.construction import Construction, ConstructionConfig

CFG = ConstructionConfig()
# робот: корпус с колёсами в base_link, лидар и коридор защитного останова
BODY = (-0.213, 0.066, 0.108)
LASER_X = -0.130
WHEEL_Y = 0.0969
GATE = {'front_x': 0.066, 'half_width': 0.14, 'distance': 0.35}


def boxes_of(side, extra=()):
    """Блоки (и лишние объекты) как прямоугольники (cx, cy, hx, hy) в системе стройки."""
    half = (CFG.block_length / 2, CFG.block_width / 2)
    return [(cx, cy, *half) for cx, cy in construction.block_centers(side, CFG)] + list(extra)


def lidar(pose, boxes, rng, noise=0.008, rays=720, max_range=12.0):
    """Точки скана в base_link: лучи из лидара до ближайшей грани прямоугольников."""
    x, y, th = pose
    ox, oy = x + LASER_X * math.cos(th), y + LASER_X * math.sin(th)
    # лидар повёрнут на pi, лучи идут по возрастанию угла в его системе
    angles = -math.pi + 2 * math.pi * np.arange(rays) / rays
    world = angles + math.pi + th
    dx, dy = np.cos(world), np.sin(world)
    dx[np.abs(dx) < 1e-12] = 1e-12
    dy[np.abs(dy) < 1e-12] = 1e-12
    best = np.full(rays, np.inf)
    for cx, cy, hx, hy in boxes:
        tx = np.sort(np.stack(((cx - hx - ox) / dx, (cx + hx - ox) / dx)), axis=0)
        ty = np.sort(np.stack(((cy - hy - oy) / dy, (cy + hy - oy) / dy)), axis=0)
        enter, leave = np.maximum(tx[0], ty[0]), np.minimum(tx[1], ty[1])
        hit = (leave >= enter) & (enter > 0)
        best = np.where(hit & (enter < best), enter, best)
    ok = best < max_range
    r = best[ok] + rng.normal(0.0, noise, ok.sum())
    a = angles[ok] + math.pi
    return np.column_stack((LASER_X + r * np.cos(a), r * np.sin(a)))


def outline(box, step=0.004):
    cx, cy, hx, hy = box
    tx = np.arange(-hx, hx + step, step)
    ty = np.arange(-hy, hy + step, step)
    return np.concatenate((
        np.column_stack((cx + tx, np.full(len(tx), cy - hy))),
        np.column_stack((cx + tx, np.full(len(tx), cy + hy))),
        np.column_stack((np.full(len(ty), cx - hx), cy + ty)),
        np.column_stack((np.full(len(ty), cx + hx), cy + ty))))


def body_clearance(pose, box):
    """Зазор между корпусом робота и прямоугольником."""
    d = outline(box) - pose[:2]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    lx, ly = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
    gap_x = np.maximum(np.maximum(BODY[0] - lx, lx - BODY[1]), 0.0)
    gap_y = np.maximum(np.abs(ly) - BODY[2], 0.0)
    return float(np.hypot(gap_x, gap_y).min())


def gate_range(scan_xy):
    """Ближайшая точка в коридоре защитного останова (дальность от лидара)."""
    inside = (np.abs(scan_xy[:, 1]) <= GATE['half_width']) \
        & (scan_xy[:, 0] >= GATE['front_x'] - 0.02)
    if not inside.any():
        return math.inf
    return float(np.hypot(scan_xy[inside, 0] - LASER_X, scan_xy[inside, 1]).min())


# разгон runtime r6: команда раз в 0.1 с подтягивается к заданной не быстрее этих ускорений
R6_ACCEL = (0.25, 0.75)


def run(side, start=(-1.0, 0.33, -0.55), seed=0, cfg=CFG, extra=(), odom_scale=1.0,
        lane_seen=True, limit=80.0, boxes=None, noise=0.008, accel=None, lane_speed=0.09,
        limits=None):
    """Заезд по стройке в простой модели: унициклом управляет станция, лидар с шумом."""
    rng = np.random.default_rng(seed)
    boxes = boxes_of(side, extra) if boxes is None else boxes
    station = Construction(cfg)
    pose = np.array(start, dtype=float)
    # одометрия в своей системе: повёрнута, сдвинута и немного врёт по масштабу
    odom = np.array((3.0, -1.5, 3.0))
    v = w = 0.0
    command = (lane_speed, 0.0)
    # привод: команда доходит через 0.06 с и отрабатывается с постоянной времени 0.16 с
    # (оценка по записям симулятора); accel — перед этим ещё и разгон runtime
    ramped = command
    pending = [command] * 6
    release = None
    scan, scan_stamp, t, dt = None, None, 0.0, 0.01
    out = {'clearance': [math.inf] * 3, 'gate': math.inf, 'wheel': 0.0, 'active': False,
           'started_at': None, 'done': False, 'time': None, 'side': 0, 'released': None,
           'blind': 0.0, 'turn': 0.0}
    for tick in range(int(limit / dt)):
        t = tick * dt
        if tick % 10 == 0:
            scan, scan_stamp = lidar(pose, boxes, rng, noise), t
            if gate_range(scan) < out['gate']:
                out['gate'], out['gate_at'] = gate_range(scan), tuple(pose)
        if tick % 7 == 0:
            obs = mission.Observation(
                now=t + 0.02, x=odom[0], y=odom[1], yaw=odom[2], speed=odom_scale * v,
                yaw_rate=odom_scale * w, lane_linear=lane_speed,
                lane_angular=0.12 * lane_speed / 0.09, lane_error=0.0 if lane_seen else None,
                scan_xy=scan, scan_stamp=scan_stamp)
            if not out['active'] and station.should_start(obs):
                out['active'], out['started_at'], out['side'] = True, tuple(pose), station.side
            if out['active']:
                command = station.step(obs) if release is None else None
                out['blind'] = max(out['blind'], station.blind)
                if command is None and release is None:
                    out['done'], out['time'], release = True, t, t
                    out['released'] = (*pose, w)
                if command is None:
                    # регулятор полосы на прямой: едет прямо
                    command = (obs.lane_linear, 0.0)
            else:
                command = (obs.lane_linear, obs.lane_angular)
        if release is not None and t - release > 0.8:
            break
        if limits is not None:
            # runtime режет команду по своим пределам скорости
            command = tuple(max(-top, min(top, value)) for value, top in zip(command, limits))
        if accel is None:
            ramped = command
        elif tick % 10 == 0:
            ramped = tuple(old + max(-rate * 0.1, min(rate * 0.1, new - old))
                           for old, new, rate in zip(ramped, command, accel))
        out['turn'] = max(out['turn'], abs(w))
        pending.append(ramped)
        applied = pending.pop(0)
        v += (applied[0] - v) * dt / 0.16
        w += (applied[1] - w) * dt / 0.16
        pose += (v * math.cos(pose[2]) * dt, v * math.sin(pose[2]) * dt, w * dt)
        odom += (odom_scale * v * math.cos(odom[2]) * dt, odom_scale * v * math.sin(odom[2]) * dt,
                 odom_scale * w * dt)
        for i in range(3):
            out['clearance'][i] = min(out['clearance'][i], body_clearance(pose, boxes[i]))
        # колёса проверяются на прямой с блоками (до неё полоса ещё изгибается)
        if pose[0] > -0.45:
            wheel = abs(pose[1]) + WHEEL_Y * abs(math.cos(pose[2]))
            if wheel > out['wheel']:
                out['wheel'], out['wheel_at'] = wheel, tuple(pose)
        odom[2] = construction.wrap(odom[2])
    out['pose'] = tuple(pose)
    return out


def test_bad_config_rejected():
    for kwargs in ({'speed': 0.0}, {'amplitude': 0.005}, {'fit_gain': 1.5},
                   {'min_start_distance': 0.9}, {'min_entry': 0.7}, {'min_points': 0},
                   {'lookahead': math.nan}, {'max_stray_fraction': 1.0},
                   {'confirm_scans': 0}, {'rival_ratio': 0.5}, {'count_share': 0.0},
                   {'turn_lag': -0.1}, {'exit_settle': -0.01}, {'max_blind_path': 0.0},
                   {'path_share': 1.0}, {'median_window': 4}, {'angular_accel': 0.0},
                   {'min_speed': 0.2}, {'layout_sigma': -0.01}, {'pass_gap': 0.0},
                   {'corridor_stop': 0.5}, {'corridor_budget': 0.0}):
        with pytest.raises(ValueError):
            ConstructionConfig(**kwargs).validate()
    CFG.validate()


def test_blocks_alternate_sides():
    left = construction.block_centers(1, CFG)
    assert left[:, 0] == pytest.approx([0.0, 0.49, 0.98])
    assert left[:, 1] == pytest.approx([0.188, -0.188, 0.188])
    assert construction.block_centers(-1, CFG)[:, 1] == pytest.approx([-0.188, 0.188, -0.188])


def test_block_distance_sign_and_index():
    points = np.array([(0.0, 0.188), (0.0, 0.0), (0.49, -0.05), (1.2, 0.188)])
    d, index = construction.block_distance(points, 1, CFG)
    assert d[0] == pytest.approx(-0.0425)
    assert d[1] == pytest.approx(0.098)
    assert d[2] == pytest.approx(0.048)
    assert d[3] == pytest.approx(0.22 - 0.0425)
    assert list(index) == [0, 0, 1, 2]


def arc(cx, cy, n, step=0.01):
    return np.column_stack((np.full(n, cx), cy + step * np.arange(n)))


def test_clusters_split_by_gap_and_size():
    wall = np.column_stack((np.full(80, 1.0), -0.4 + 0.01 * np.arange(80)))
    scan = np.vstack((arc(0.5, -0.3, 10), arc(0.6, 0.2, 8), wall, arc(0.4, 0.5, 2),
                      arc(3.0, 0.0, 10)))
    clusters = construction.split_clusters(scan, CFG)
    # стена слишком длинная, две точки — слишком мало, дальняя группа за max_range
    assert [len(c) for c in clusters] == [10, 8]


def test_clusters_join_across_scan_start():
    scan = np.vstack((arc(-0.5, 0.0, 5), arc(0.5, 0.3, 6), arc(-0.5, -0.05, 5)))
    clusters = construction.split_clusters(scan, CFG)
    assert sorted(len(c) for c in clusters) == [6, 10]
    assert construction.split_clusters(None, CFG) == []
    assert construction.split_clusters(np.empty((0, 2)), CFG) == []


@pytest.mark.parametrize('side', [1, -1])
def test_fit_pose_recovers_pose(side):
    rng = np.random.default_rng(1)
    for true in ((-0.6, 0.15, -0.4), (0.25, 0.02 * side, 0.6 * side), (0.8, -0.1 * side, 0.2)):
        scan = lidar(true, boxes_of(side), rng)
        # начальное приближение — как после шага по одометрии
        guess = (true[0] + 0.015, true[1] - 0.015, true[2] + 0.03)
        pose, count, rms = construction.fit_pose(scan, guess, side, CFG)
        assert count >= CFG.min_points
        assert rms < CFG.max_rms
        assert pose[:2] == pytest.approx(true[:2], abs=0.012)
        assert pose[2] == pytest.approx(true[2], abs=0.03)


@pytest.mark.parametrize('side', [1, -1])
def test_find_blocks_gives_side_and_pose(side):
    rng = np.random.default_rng(2)
    # занятая клетка парковки сбоку от полосы не должна мешать
    marker = (0.49, 0.87, 0.06, 0.09)
    for true in ((-0.7, 0.2, -0.4), (-0.6, -0.1, 0.5), (-0.4, 0.0, 0.0), (-1.0, 0.3, -0.6)):
        found = construction.find_blocks(lidar(true, boxes_of(side, [marker]), rng), CFG)
        assert found is not None
        pose, found_side, _ = found
        assert found_side == side
        assert pose[:2] == pytest.approx(true[:2], abs=0.025)
        assert pose[2] == pytest.approx(true[2], abs=0.04)


def test_find_blocks_rejects_other_scenes():
    rng = np.random.default_rng(3)
    pose = (-0.6, 0.0, 0.0)
    one = boxes_of(1)[:1]
    wall = [(0.5, 0.0, 0.01, 1.0)]
    # два одиночных предмета на расстоянии блоков, но не той формы
    posts = [(0.0, 0.188, 0.01, 0.01), (0.49, -0.188, 0.01, 0.01)]
    # лишний предмет в полосе между блоками
    stray = boxes_of(1) + [(0.25, 0.05, 0.05, 0.05)]
    for boxes in ([], one, wall, one + wall, posts, stray):
        assert construction.find_blocks(lidar(pose, boxes, rng), CFG) is None
    assert construction.find_blocks(None, CFG) is None


@pytest.mark.parametrize('side', [1, -1])
def test_path_passes_blocks_on_free_side(side):
    for i, (bx, by) in enumerate(construction.block_centers(side, CFG)):
        y, heading, _ = construction.path(bx, side, CFG)
        # ось колёс на стороне, противоположной блоку, и почти вдоль полосы
        assert y * by < 0
        assert abs(y) == pytest.approx(CFG.amplitude, abs=0.005)
        assert abs(heading) < 0.15
    assert construction.path(-1.0, side, CFG) == (0.0, 0.0, 0.0)
    assert construction.path(2.0, side, CFG) == (0.0, 0.0, 0.0)


def test_path_is_continuous_with_matching_heading():
    xs = np.arange(-0.6, 1.6, 0.002)
    for side in (1, -1):
        ys, headings = np.array([construction.path(x, side, CFG)[:2] for x in xs]).T
        assert np.abs(np.diff(ys)).max() < 0.003
        slope = np.gradient(ys, xs)
        assert np.abs(np.tan(headings) - slope)[2:-2].max() < 0.03


@pytest.mark.parametrize('entry', [None, (-0.8, 0.19, -0.4), (-0.5, -0.05, 0.2)])
def test_path_curvature_has_no_jumps(entry):
    # привод с ограниченным угловым ускорением не отработает скачок кривизны
    xs = np.arange(-0.9, 1.6, 0.002)
    for side in (1, -1):
        curvature = np.array([construction.path(x, side, CFG, entry)[2] for x in xs])
        assert np.abs(np.diff(curvature)).max() < 0.5
        assert np.abs(curvature).max() < 7.0


def test_entry_starts_from_given_pose():
    entry = (-0.8, 0.19, -0.4)
    y, heading, curvature = construction.path(-0.8, 1, CFG, entry)
    assert (y, curvature) == (0.19, 0.0)
    assert heading == pytest.approx(math.atan(-0.4))
    # до начала захода — прямая с тем же наклоном
    assert construction.path(-0.9, 1, CFG, entry)[0] == pytest.approx(0.19 + 0.04)
    # к первой вершине заход приходит туда же, что и без него
    assert construction.path(0.0, 1, CFG, entry) == pytest.approx(construction.path(0.0, 1, CFG))
    # слишком близкое начало отодвигается назад на min_entry
    late = construction.path(CFG.phase - CFG.min_entry, 1, CFG, (-0.05, 0.0, 0.0))
    assert late == pytest.approx((0.0, 0.0, 0.0))


def test_path_ends_straight_on_lane_axis():
    done = CFG.phase + 2 * CFG.block_spacing + CFG.exit_length
    for side in (1, -1):
        y, heading, curvature = construction.path(done - 0.001, side, CFG)
        # в конце возврата нет ни смещения, ни перекоса, ни кривизны
        assert abs(y) < 1e-4 and abs(heading) < 0.01 and abs(curvature) < 0.5
        assert construction.path(done + 0.01, side, CFG) == (0.0, 0.0, 0.0)


def test_speed_limit_keeps_turn_rate_and_acceleration_within_drive_share():
    xs = np.arange(-0.7, 1.5, 0.02)
    for cfg in (CFG, ConstructionConfig(max_angular=0.3, min_speed=0.02),
                ConstructionConfig(angular_accel=0.3)):
        speeds = np.array([construction.speed_limit(x, 1, cfg) for x in xs])
        curvature = np.array([construction.path(x, 1, cfg)[2] for x in xs])
        assert speeds.max() == pytest.approx(cfg.speed) and speeds.min() >= cfg.min_speed
        assert (speeds * np.abs(curvature)).max() <= cfg.path_share * cfg.max_angular + 1e-6
        change = np.abs(np.gradient(curvature, xs))
        # с запасом на грубую разность у стыка с прямой
        assert (speeds ** 2 * change).max() <= 1.5 * cfg.path_share * cfg.angular_accel
    # предел runtime 0.3 рад/с: в вершинах змейки робот едет вдвое медленнее
    assert construction.speed_limit(0.0, 1, ConstructionConfig(max_angular=0.3)) < 0.05


def test_steer_returns_to_path_within_limits():
    x = -1.0  # прямой участок до захода: путь идёт по оси
    assert construction.steer((x, 0.0, 0.0), 1, CFG) == pytest.approx((CFG.speed, 0.0))
    left = construction.steer((x, 0.05, 0.0), 1, CFG)
    right = construction.steer((x, -0.05, 0.0), 1, CFG)
    assert left[1] < 0 < right[1]
    # сильно развёрнут: едет медленнее и доворачивает
    linear, angular = construction.steer((x, 0.0, 1.5), 1, CFG, 0.0)
    assert linear == pytest.approx(0.3 * CFG.speed)
    assert -CFG.max_angular <= angular < -0.9
    fast = ConstructionConfig(angular_accel=5.0)
    assert construction.steer((x, 0.0, 1.5), 1, fast, 0.0)[1] == -fast.max_angular


def test_steer_correction_respects_angular_acceleration():
    # ошибка курса 0.3 рад: доворот не быстрее, чем привод успеет погасить
    _, angular = construction.steer((-1.0, 0.0, -0.3), 1, CFG, 0.0)
    spare = (1 - CFG.path_share) * CFG.angular_accel
    assert angular == pytest.approx(math.sqrt(2 * spare * 0.3))
    assert angular < CFG.heading_gain * 0.3
    # малая ошибка исправляется пропорционально
    _, angular = construction.steer((-1.0, 0.0, -0.01), 1, CFG, 0.0)
    assert angular == pytest.approx(CFG.heading_gain * 0.01)


def test_steer_uses_measured_rates_to_look_ahead():
    # робот уже поворачивает к пути: через turn_lag ошибки не будет, команда меньше
    still = construction.steer((-1.0, 0.0, -0.1), 1, CFG, 0.1, 0.0)
    turning = construction.steer((-1.0, 0.0, -0.1), 1, CFG, 0.1, 0.4)
    assert 0 < turning[1] < still[1]
    assert construction.predict((0.0, 0.0, 0.0), 0.1, 0.5, 0.2) == pytest.approx(
        (0.02 * math.cos(0.05), 0.02 * math.sin(0.05), 0.1))


def test_scan_median_reduces_noise_and_keeps_edges():
    rng = np.random.default_rng(3)
    clean = lidar((-0.7, 0.0, 0.0), boxes_of(1), rng, noise=0.0)
    noisy = lidar((-0.7, 0.0, 0.0), boxes_of(1), rng, noise=0.03)

    def ranges(points):
        return np.hypot(points[:, 0] - LASER_X, points[:, 1])

    smooth = construction.smooth_scan(noisy, CFG)
    assert np.std(ranges(smooth) - ranges(clean)) < 0.6 * np.std(ranges(noisy) - ranges(clean))
    # без шума грани блоков остаются на месте, меняются только лучи у их краёв
    moved = np.abs(ranges(construction.smooth_scan(clean, CFG)) - ranges(clean))
    assert (moved < 1e-9).mean() > 0.6 and np.median(moved) == 0.0
    assert construction.smooth_scan(None, CFG) is None


def observation(pose, side, rng, stamp, **kwargs):
    return mission.Observation(now=stamp, x=pose[0], y=pose[1], yaw=pose[2], lane_linear=0.09,
                               scan_xy=lidar(pose, boxes_of(side), rng), scan_stamp=stamp,
                               **kwargs)


def test_starts_only_near_first_block():
    rng = np.random.default_rng(4)
    station = Construction(CFG)
    assert not station.should_start(mission.Observation(now=0.0))
    assert not station.should_start(observation((-1.2, 0.0, 0.0), 1, rng, 1.0))
    # уже рядом с блоком или сильно поперёк полосы: объезд не начинать
    assert not station.should_start(observation((-0.1, -0.15, 0.0), 1, rng, 2.0))
    assert not station.should_start(observation((-0.6, 0.0, 1.3), 1, rng, 3.0))
    assert not station.should_start(observation((-0.6, 0.0, 1.3), 1, rng, 3.1))


def test_start_needs_same_layout_on_consecutive_scans():
    rng = np.random.default_rng(4)
    station = Construction(CFG)
    assert not station.should_start(observation((-0.62, 0.1, -0.3), 1, rng, 1.0))
    # другая сторона первого блока: счёт подтверждений начинается заново
    assert not station.should_start(observation((-0.61, 0.1, -0.3), -1, rng, 1.1))
    near = observation((-0.6, 0.1, -0.3), -1, rng, 1.2)
    assert station.should_start(near)
    assert station.side == -1
    assert station.from_odom(near.x, near.y, near.yaw) == pytest.approx((-0.6, 0.1, -0.3),
                                                                        abs=0.02)


def test_anchor_maps_odometry_to_block_frame():
    station = Construction(CFG)
    station.anchor((3.0, -1.5, 3.0), (-0.6, 0.1, -0.3))
    assert station.from_odom(3.0, -1.5, 3.0) == pytest.approx((-0.6, 0.1, -0.3))
    # 0.1 м вперёд по одометрии — 0.1 м вдоль курса в системе стройки
    moved = station.from_odom(3.0 + 0.1 * math.cos(3.0), -1.5 + 0.1 * math.sin(3.0), -3.1)
    assert moved[:2] == pytest.approx((-0.6 + 0.1 * math.cos(-0.3), 0.1 + 0.1 * math.sin(-0.3)))
    assert moved[2] == pytest.approx(-0.3 + (2 * math.pi - 6.1))


def test_odometry_is_interpolated_to_scan_time():
    station = Construction(CFG)
    station.new_scan(mission.Observation(now=1.0, x=0.0, y=0.0, yaw=3.1))
    station.new_scan(mission.Observation(now=1.1, x=0.02, y=0.01, yaw=-3.1))
    x, y, yaw = station.odom_at(1.05)
    assert (x, y) == pytest.approx((0.01, 0.005))
    # курс переходит через pi без скачка
    assert construction.wrap(yaw - math.pi) == pytest.approx(0.0, abs=1e-6)
    assert station.odom_at(0.5) == (0.0, 0.0, 3.1)
    assert station.odom_at(2.0) == (0.02, 0.01, -3.1)


def test_odometry_jump_keeps_pose_in_block_frame():
    rng = np.random.default_rng(12)
    station = Construction(CFG)
    # первые шаги узла: одометрия ещё не пришла (нули), станция уже включилась
    for k, x in enumerate((-0.62, -0.61, -0.60)):
        obs = observation((x, 0.0, 0.0), 1, rng, 1.0 + 0.1 * k)
        obs.x, obs.y, obs.yaw = 0.0, 0.0, 0.0
        started = station.should_start(obs)
    assert started
    # пришло первое сообщение одометрии: её значения далеко от нулей
    obs = observation((-0.595, 0.0, 0.0), 1, rng, 1.3)
    obs.x, obs.y, obs.yaw = -6.76, -2.77, 2.25
    command = station.step(obs)
    pose = station.from_odom(obs.x, obs.y, obs.yaw)
    assert pose == pytest.approx((-0.595, 0.0, 0.0), abs=0.02)
    # робот по-прежнему на оси полосы и едет прямо, а не разворачивается
    assert command[0] == pytest.approx(CFG.speed, abs=0.005)
    assert abs(command[1]) < 0.3


def test_returns_control_when_blocks_are_not_where_expected():
    rng = np.random.default_rng(13)
    station = Construction(CFG)
    for k, x in enumerate((-0.61, -0.60)):
        started = station.should_start(observation((x, 0.0, 0.0), 1, rng, 1.0 + 0.1 * k))
    assert started
    # дальше лидар блоков не видит: станция едет по одометрии, но недолго
    travelled = None
    for k in range(1, 80):
        x = -0.60 + 0.01 * k
        obs = mission.Observation(now=1.1 + 0.1 * k, x=x, y=0.0, yaw=0.0, lane_linear=0.09,
                                  scan_xy=np.empty((0, 2)), scan_stamp=1.1 + 0.1 * k)
        if station.step(obs) is None:
            travelled = 0.01 * k
            break
    assert travelled == pytest.approx(CFG.max_blind_path, abs=0.03)


def test_same_scan_is_not_used_twice():
    rng = np.random.default_rng(5)
    station = Construction(CFG)
    far = observation((-1.2, 0.0, 0.0), 1, rng, 1.0)
    assert station.new_scan(far)
    assert not station.new_scan(far)


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('start', [(-1.0, 0.33, -0.55), (-1.1, 0.0, 0.0), (-0.9, -0.1, 0.3)])
def test_drives_around_blocks_without_touching(side, start):
    out = run(side, start=start, seed=7)
    assert out['done'] and out['side'] == side
    # зазор корпуса до каждого блока, запас до порога защиты 0.35 м, колёса в полосе 0.65 м
    assert min(out['clearance']) > 0.05
    assert out['gate'] > 0.40
    assert out['wheel'] < 0.30
    # поправки по лидару шли всё время
    assert out['blind'] < 0.1
    # управление отдано на оси полосы, без перекоса и почти без вращения
    x, y, th, rate = out['released']
    assert abs(y) < 0.015 and abs(th) < 0.06 and abs(rate) < 0.15
    # после отдачи робот не доворачивает по инерции
    assert abs(out['pose'][1]) < 0.02
    assert abs(out['pose'][2]) < 0.06


def test_follows_blocks_placed_off_the_marks():
    # блоки сдвинуты на 2–3 см от разметки: зазор держится относительно ближнего блока
    shifts = ((0.02, -0.02), (-0.02, 0.025), (0.015, -0.025))
    for side in (1, -1):
        boxes = [(b[0] + dx, b[1] + side * dy, b[2], b[3])
                 for b, (dx, dy) in zip(boxes_of(side), shifts)]
        out = run(side, seed=10, boxes=boxes)
        assert out['done'] and out['side'] == side
        assert min(out['clearance']) > 0.035
        assert out['gate'] > 0.40


def test_tolerates_noisier_lidar():
    for side in (1, -1):
        out = run(side, seed=11, noise=0.02)
        assert out['done'] and out['side'] == side
        assert min(out['clearance']) > 0.05


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('start', [(-1.0, 0.33, -0.55), (-1.1, 0.0, 0.0)])
def test_drives_around_blocks_with_slow_drive_acceleration(side, start):
    # разгон runtime r6 при скоростях симулятора: зазоры и запас до защиты те же
    out = run(side, start=start, seed=3, accel=R6_ACCEL, lane_speed=0.22)
    assert out['done'] and out['side'] == side
    assert min(out['clearance']) > 0.06
    assert out['gate'] > 0.45
    assert out['wheel'] < 0.30
    x, y, th, rate = out['released']
    assert abs(y) < 0.015 and abs(th) < 0.06 and abs(rate) < 0.15


def test_drives_around_blocks_within_r6_speed_limits():
    # пределы runtime r6 (0.1 м/с, 0.3 рад/с): станция, которой задан max_angular 0.3,
    # сама едет медленнее в вершинах змейки и не просит больше, чем даст привод
    cfg = ConstructionConfig(max_angular=0.3, min_speed=0.02)
    for side in (1, -1):
        out = run(side, start=(-1.1, 0.0, 0.0), seed=5, cfg=cfg, accel=R6_ACCEL,
                  limits=(0.1, 0.3), limit=200.0)
        assert out['done'] and out['side'] == side
        assert min(out['clearance']) > 0.06
        assert out['gate'] > 0.45
        assert out['turn'] <= 0.3


@pytest.mark.parametrize('seed', range(4))
def test_lidar_noise_of_three_centimetres(seed):
    # расстановка распознаётся, поправки по лидару идут, блоки не задеты
    for side in (1, -1):
        out = run(side, seed=seed, noise=0.03, accel=R6_ACCEL)
        assert out['done'] and out['side'] == side
        assert min(out['clearance']) > 0.05
        assert out['blind'] < 0.1


def test_survives_odometry_error_and_parking_marker():
    marker = (0.49, 0.87, 0.06, 0.09)
    for side in (1, -1):
        out = run(side, seed=8, odom_scale=1.08, extra=[marker])
        assert out['done']
        assert min(out['clearance']) > 0.05
        assert out['gate'] > 0.40


def test_releases_after_extra_distance_when_lane_is_lost():
    seen = run(1, seed=9)
    lost = run(1, seed=9, lane_seen=False)
    assert seen['done'] and lost['done']
    assert lost['released'][0] - seen['released'][0] == pytest.approx(CFG.release_extra,
                                                                      abs=0.03)


# расстановка на настоящей трассе 22.12 по видео (первый блок справа): блоки стоят вплотную
# к лентам, шаг меньше регламентного
TRACK = ((0.0, -0.236, 0.0435, 0.090), (0.452, 0.233, 0.045, 0.089),
         (0.866, -0.230, 0.040, 0.091))
# настройки для робота, как в tools/robot/race.yaml
ROBOT = ConstructionConfig(max_angular=0.6, block_spacing=0.45, block_offset=0.21,
                           layout_sigma=0.03, turn_lag=0.8, heading_gain=2.0,
                           corridor_stop=0.38, corridor_slow=0.48)


def track_boxes(side, shifts=((0.0, 0.0),) * 3):
    return [(x + dx, -side * (y + dy), hx, hy)
            for (x, y, hx, hy), (dx, dy) in zip(TRACK, shifts)]


@pytest.mark.parametrize('side', [1, -1])
def test_fixed_layout_misses_blocks_of_the_real_track(side):
    # почему нужна подстройка: по точной разметке настоящие блоки почти не узнаются
    rng = np.random.default_rng(20)
    found = [construction.find_blocks(lidar((-0.6, 0.0, 0.0), track_boxes(side), rng), CFG)
             for _ in range(20)]
    assert sum(item is not None for item in found) < 10


@pytest.mark.parametrize('side', [1, -1])
def test_layout_is_estimated_from_scan(side):
    rng = np.random.default_rng(21)
    marker = (0.49, 0.87, 0.06, 0.09)
    for boxes, truth in ((track_boxes(side), (0.452, 0.414, 0.236, 0.233, 0.230)),
                         (boxes_of(side), (0.49, 0.49, 0.188, 0.188, 0.188))):
        layouts = []
        for _ in range(15):
            scan = construction.smooth_scan(
                lidar((-0.6, 0.05, 0.1), boxes + [marker], rng), ROBOT)
            pose, found_side, layout = construction.find_blocks(scan, ROBOT)
            assert found_side == side
            assert pose[0] == pytest.approx(-0.6, abs=0.03)
            assert pose[2] == pytest.approx(0.1, abs=0.08)
            layouts.append(layout)
        # шаги видны хорошо, смещения от оси — с точностью до общего сдвига и перекоса
        assert np.mean(layouts, axis=0)[:2] == pytest.approx(truth[:2], abs=0.03)
        assert np.mean(layouts, axis=0)[2:] == pytest.approx(truth[2:], abs=0.045)


def test_far_block_is_not_matched_by_its_hidden_face():
    # передняя грань блока, у которого шаг больше ожидаемого, рядом с задней гранью модели:
    # подгонка не должна сокращать шаг на длину блока
    rng = np.random.default_rng(22)
    for _ in range(20):
        scan = construction.smooth_scan(lidar((-0.79, 0.0, 0.0), boxes_of(1), rng), ROBOT)
        _, _, layout = construction.find_blocks(scan, ROBOT)
        assert layout[1] > 0.44


def test_adjusted_layout_still_rejects_other_scenes():
    rng = np.random.default_rng(3)
    pose = (-0.6, 0.0, 0.0)
    one = boxes_of(1)[:1]
    wall = [(0.5, 0.0, 0.01, 1.0)]
    stray = track_boxes(1) + [(0.25, 0.05, 0.05, 0.05)]
    # шаг больше допустимого отклонения
    wide = [(1.35 * x, y, hx, hy) for x, y, hx, hy in track_boxes(1)]
    for boxes in ([], one, wall, one + wall, stray, wide):
        assert construction.find_blocks(lidar(pose, boxes, rng), ROBOT) is None


@pytest.mark.parametrize('side', [1, -1])
def test_adjusted_path_keeps_gap_to_each_block(side):
    layout = (0.45, 0.41, 0.236, 0.20, 0.23)
    centers = construction.block_centers(side, ROBOT, layout)
    for (bx, by), offset in zip(centers, layout[2:]):
        y, heading, _ = construction.path(bx + ROBOT.phase, side, ROBOT, None, layout)
        gap = abs(y) + offset - ROBOT.block_width / 2 - ROBOT.robot_half_width
        assert y * by < 0 and abs(heading) < 1e-6
        assert gap == pytest.approx(ROBOT.pass_gap, abs=1e-6)
    xs = np.arange(-0.9, 1.6, 0.002)
    for entry in (None, (-0.8, 0.19, -0.4)):
        ys, _, bends = np.array([construction.path(x, side, ROBOT, entry, layout)
                                 for x in xs]).T
        assert np.abs(np.diff(ys)).max() < 0.003
        assert np.abs(np.diff(bends)).max() < 0.5
    end = construction.path_end(ROBOT, layout)
    assert construction.path(end + 0.01, side, ROBOT, None, layout) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('shifts', [((0.0, 0.0),) * 3,
                                    ((0.0, 0.03), (-0.03, -0.03), (0.03, 0.03)),
                                    ((0.0, -0.02), (0.03, 0.02), (0.0, 0.0))])
def test_drives_around_blocks_of_the_real_track(side, shifts):
    boxes = track_boxes(side, shifts)
    out = run(side, start=(-1.1, 0.05, -0.1), boxes=boxes, cfg=ROBOT, seed=4, accel=R6_ACCEL,
              lane_speed=0.11, limits=(0.25, 0.7))
    assert out['done'] and out['side'] == side
    assert min(out['clearance']) > 0.045
    assert out['gate'] > 0.38
    assert out['wheel'] < 0.30


def test_same_settings_drive_around_regulation_layout():
    for side in (1, -1):
        out = run(side, start=(-1.1, 0.05, -0.1), cfg=ROBOT, seed=5, accel=R6_ACCEL,
                  lane_speed=0.11, limits=(0.25, 0.7))
        assert out['done'] and out['side'] == side
        assert min(out['clearance']) > 0.06
        assert out['gate'] > 0.40


def test_station_stops_and_turns_away_before_gate_threshold():
    station = Construction(ROBOT)
    station.side = 1
    # второй блок (справа от оси) впереди справа: отворачивать влево, не вперёд
    pose = (0.2, -0.1, -0.2)
    assert station.keep_clear(0.60, pose, (0.1, -0.2)) == (0.1, -0.2)
    slower = station.keep_clear(0.43, pose, (0.1, -0.2))
    assert slower == pytest.approx((0.05, -0.2))
    assert station.keep_clear(0.37, pose, (0.1, -0.2)) == (0.0, ROBOT.corridor_turn)
    # регулятор и сам крутит в нужную сторону быстрее
    assert station.keep_clear(0.37, pose, (0.1, 0.5)) == (0.0, 0.5)
    # первый блок слева от оси
    left = station.keep_clear(0.37, (-0.4, 0.0, 0.2), (0.1, 0.0))
    assert left == (0.0, -ROBOT.corridor_turn)
    assert station.note == 'блок 1 в коридоре защиты, отворачиваю на месте'
    station.keep_clear(0.60, pose, (0.1, 0.0))
    assert station.note == ''


def test_station_does_not_swing_between_two_close_blocks():
    # отворот от второго блока вводит в коридор третий и обратно: на одном месте робот
    # поворачивает не больше corridor_budget, а потом медленно едет по траектории
    station = Construction(ROBOT)
    station.side = 1
    swings = 0
    for k in range(40):
        yaw = 0.1 * (-1) ** k
        linear, angular = station.keep_clear(0.37, (0.5, 0.1, yaw), (0.1, 0.2))
        swings += linear == 0.0
        if linear > 0:
            assert (linear, angular) == (ROBOT.min_speed, 0.2)
    assert 1 <= swings <= 4
    # проехал дальше: снова можно отворачивать
    assert station.keep_clear(0.37, (0.6, 0.1, 0.0), (0.1, 0.2))[0] == 0.0


@pytest.mark.parametrize('seed', range(3))
def test_passes_close_blocks_without_getting_stuck(seed):
    # шаг между вторым и третьим 0.36 м, первый и третий на 3 см ближе к оси: теснее
    # станция уже не проходит, запаса до порога защиты 0.35 м почти нет. Здесь проверяется,
    # что робот не качается между двумя блоками до конца попытки
    for side in (1, -1):
        boxes = [(0.0, -side * -0.206, 0.0435, 0.09), (0.48, -side * 0.233, 0.045, 0.09),
                 (0.84, -side * -0.20, 0.04, 0.09)]
        out = run(side, start=(-1.1, 0.05, -0.1), boxes=boxes, cfg=ROBOT, seed=seed,
                  accel=R6_ACCEL, lane_speed=0.11, limits=(0.25, 0.7))
        assert out['done'] and out['time'] < 45
        assert min(out['clearance']) > 0.01
        assert out['gate'] > 0.33


def test_note_tells_measured_layout():
    rng = np.random.default_rng(24)
    station = Construction(ROBOT)
    for k in range(2):
        scan = lidar((-0.6, 0.0, 0.0), track_boxes(1), rng)
        started = station.should_start(mission.Observation(
            now=1.0 + 0.1 * k, scan_xy=scan, scan_stamp=1.0 + 0.1 * k))
    assert started
    # узел читает сообщение после первого шага станции
    station.step(mission.Observation(now=1.1, scan_xy=scan, scan_stamp=1.1))
    assert station.note.startswith('первый блок слева в 0.')
    assert 'шаги 0.4' in station.note


def test_corridor_range_matches_gate():
    rng = np.random.default_rng(23)
    for pose in ((-0.3, 0.1, 0.3), (0.1, -0.1, 0.5), (-0.6, 0.0, 0.0)):
        scan = lidar(pose, boxes_of(1), rng)
        assert construction.corridor_range(scan, CFG) == pytest.approx(gate_range(scan))
    assert construction.corridor_range(None, CFG) == math.inf
    assert construction.corridor_range(np.empty((0, 2)), CFG) == math.inf


def test_station_is_registered_and_runs_in_mission():
    from robocar_mission.registry import STATIONS
    assert STATIONS['CONSTRUCTION'] is Construction
    m = mission.Mission(mission.MissionConfig(), [Construction(CFG)], 'CONSTRUCTION')
    rng = np.random.default_rng(6)
    assert m.step(observation((-1.6, 0.0, 0.0), 1, rng, 1.0)) == (0.09, 0.0)
    assert m.state == mission.CRUISE
    assert m.step(observation((-0.61, 0.0, 0.0), 1, rng, 1.9)) == (0.09, 0.0)
    command = m.step(observation((-0.6, 0.0, 0.0), 1, rng, 2.0))
    assert m.state == 'CONSTRUCTION'
    assert command[0] > 0


# блоки поставили теснее, чем 22.12 (tools/robot/race.yaml)
CLOSE = replace(ROBOT, max_angular=0.7, min_speed=0.08, corridor_turn=0.5, block_spacing=0.38,
                step_sigma=0.055, pivot_step=0.37, least_step=0.27)


def close_boxes(side, first, second, offset=0.21):
    return [(x, -side * -y, 0.0425, 0.09) for x, y in
            ((0.0, offset), (first, -offset), (first + second, offset))]


@pytest.mark.parametrize('steps', [(0.25, 0.24), (0.33, 0.33), (0.40, 0.46), (0.50, 0.31)])
@pytest.mark.parametrize('side', [1, -1])
def test_steps_are_measured_in_wide_range(side, steps):
    rng = np.random.default_rng(3)
    found = construction.find_blocks(
        lidar((-0.7, 0.05, 0.0), close_boxes(side, *steps), rng), CLOSE)
    assert found is not None and found[1] == side
    assert found[2][:2] == pytest.approx(steps, abs=0.03)


@pytest.mark.parametrize('steps', [(0.33, 0.33), (0.36, 0.36), (0.40, 0.33), (0.33, 0.46)])
def test_broken_line_passes_gaps_across(steps):
    layout = (*steps, 0.21, 0.21, 0.21)
    points, slopes = construction.pivots(1, CLOSE, layout)
    centers = construction.block_centers(1, CLOSE, layout)
    for (x, y), block in zip(points, centers):
        # вершина на свободной стороне и колёса не дальше ленты
        assert y * block[1] < 0 and abs(y) <= 0.18
    for i, slope in enumerate(slopes):
        # от прямой до углов соседних блоков дальше, чем полуширина робота с запасом 3 см
        for block, corner in ((centers[i], 0.0425), (centers[i + 1], -0.0425)):
            x, y = block[0] + corner, block[1] - math.copysign(0.09, block[1])
            line = points[i][1] + slope * (x - points[i][0])
            assert abs(y - line) * math.cos(math.atan(slope)) > 0.108 + 0.03


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('steps', [(0.34, 0.34), (0.36, 0.36)])
def test_passes_close_blocks_with_turns_in_place(side, steps):
    out = run(side, start=(-1.1, 0.05, -0.1), boxes=close_boxes(side, *steps), cfg=CLOSE,
              accel=(0.25, 0.75), lane_speed=0.11, limits=(0.25, 0.7))
    assert out['done'] and min(out['clearance']) > 0.03 and out['gate'] > 0.35


def test_usual_layout_is_driven_without_turns_in_place():
    station = Construction(CLOSE)
    station.side, station.layout = 1, (0.40, 0.46, 0.21, 0.21, 0.21)
    station.entry = (-0.7, 0.0, 0.0)
    station.step(mission.Observation(now=0.1, x=-0.6, y=0.0, yaw=0.0, lane_linear=0.09))
    assert not station.broken


def test_too_close_blocks_stop_the_station():
    out = run(1, start=(-1.1, 0.05, -0.1), boxes=close_boxes(1, 0.25, 0.24), cfg=CLOSE,
              accel=(0.25, 0.75), lane_speed=0.11, limits=(0.25, 0.7), limit=25.0)
    assert out['active'] and not out['done']
    assert out['gate'] > 0.35 and out['pose'][0] < -0.3
