from dataclasses import replace
import math

import cv2
import numpy as np
import pytest
from robocar_mission import finish, gate, mission

CFG = gate.GateConfig()
ROAD = (92, 88, 86)
WHITE = (245, 245, 245)
RED = (25, 43, 132)
ORANGE = (10, 87, 245)
TEAL = (122, 140, 34)
# цвета настоящей трассы (BGR из HSV OpenCV по фото): тёмно-синий асфальт [107, 46, 94],
# белая стоп-линия [23, 9, 244], белая лента [12, 48, 206]
REAL_ROAD = (94, 84, 77)
REAL_LINE = (235, 241, 244)
REAL_TAPE = (167, 178, 206)


def to_pixel(forward, lateral, cfg=CFG, width=640, height=480):
    f = gate.focal(width, cfg)
    c, s = math.cos(cfg.camera_pitch), math.sin(cfg.camera_pitch)
    depth = c * forward + s * cfg.camera_height
    return (width / 2 + f * lateral / depth,
            height / 2 + f * (c * cfg.camera_height - s * forward) / depth)


def road(*quads, ground=ROAD, paint=WHITE):
    """Кадр с дорогой и белыми четырёхугольниками на полу (вперёд, вбок)."""
    image = np.full((480, 640, 3), ground, np.uint8)
    for quad in quads:
        pts = np.array([to_pixel(f, la) for f, la in quad]) * 16
        cv2.fillPoly(image, [np.round(pts).astype(np.int32)], paint, shift=4)
    return image


def band(near, far, left=-0.16, right=0.16):
    return ((near, left), (near, right), (far, right), (far, left))


def tilted(near, angle, thick=0.04, half=0.18):
    """Линия поперёк, повёрнутая на angle рад: на оси её ближняя кромка на near."""
    t = math.tan(angle)
    return ((near - half * t, -half), (near + half * t, half),
            (near + thick + half * t, half), (near + thick - half * t, -half))


def brighter(image, gain):
    return np.clip(image.astype(float) * gain, 0, 255).astype(np.uint8)


def glare(image, row, col, sy, sx, amp=180):
    """Мягкое пятно блика (гауссово), добавленное ко всем каналам."""
    yy, xx = np.mgrid[0:image.shape[0], 0:image.shape[1]]
    spot = amp * np.exp(-0.5 * (((yy - row) / sy) ** 2 + ((xx - col) / sx) ** 2))
    return np.clip(image + spot[..., None], 0, 255).astype(np.uint8)


def ground_band(image, near, far, amp, blur=0.0, mullions=0):
    """Яркая полоса на полу поперёк (отражение окна), с переплётами и размытыми краями."""
    layer = np.zeros(image.shape[:2], np.float32)
    top, bottom = to_pixel(far, 0.0)[1], to_pixel(near, 0.0)[1]
    layer[int(top):int(math.ceil(bottom))] = 1.0
    if mullions:
        layer[:, ::mullions] = 0.0
        layer[:, 1::mullions] = 0.0
        layer[:, 2::mullions] = 0.0
    if blur:
        layer = cv2.GaussianBlur(layer, (0, 0), blur)
    return np.clip(image + amp * layer[..., None], 0, 255).astype(np.uint8)


@pytest.mark.parametrize('near', [0.12, 0.30, 0.55, 0.80])
def test_stop_line_distance(near):
    d = gate.stop_line_distance(road(band(near, near + 0.04)), CFG)
    assert d == pytest.approx(near, abs=0.02)


def test_nearest_of_two_lines():
    lines = gate.stop_lines(road(band(0.6, 0.64), band(0.3, 0.34)), CFG)
    assert [d for d, _ in lines] == pytest.approx([0.3, 0.6], abs=0.02)


@pytest.mark.parametrize('quad', [
    band(0.3, 0.34, -0.06, 0.06),  # надпись «СТОП» уже полосы
    band(0.3, 0.6),  # широкое белое пятно, а не линия
    ((0.1, 0.18), (0.1, 0.21), (0.9, 0.21), (0.9, 0.18)),  # продольная лента
    ((0.2, -0.3), (0.23, -0.3), (0.7, 0.3), (0.67, 0.3)),  # косая лента на повороте
    tilted(0.4, 0.45),  # линия под 26 градусов к перпендикуляру курса
])
def test_not_a_stop_line(quad):
    assert gate.stop_line_distance(road(quad), CFG) is None


def test_line_out_of_range_is_ignored():
    assert gate.stop_line_distance(road(band(1.2, 1.24)), CFG) is None


@pytest.mark.parametrize('angle', [-0.15, 0.1, 0.18])
def test_slightly_tilted_line(angle):
    d = gate.stop_line_distance(road(tilted(0.45, angle)), CFG)
    assert d == pytest.approx(0.45, abs=0.03)


@pytest.mark.parametrize('gain', [0.5, 0.7, 1.0, 1.3, 1.6])
@pytest.mark.parametrize('ground, paint', [(ROAD, WHITE), (REAL_ROAD, REAL_LINE),
                                           (REAL_ROAD, REAL_TAPE)])
def test_line_under_other_light_and_palette(gain, ground, paint):
    # белое не по абсолютной яркости, а светлее асфальта перед роботом
    image = brighter(road(band(0.5, 0.54), ground=ground, paint=paint), gain)
    assert gate.stop_line_distance(image, CFG) == pytest.approx(0.5, abs=0.02)


@pytest.mark.parametrize('row, col, sy, sx', [
    (300, 320, 6, 160),   # вытянутое поперёк пятно — как линия по форме, но края мягкие
    (260, 300, 4, 200),
    (380, 320, 12, 250),  # широкое пятно у робота
    (225, 320, 3, 300),   # у горизонта
])
@pytest.mark.parametrize('ground', [ROAD, REAL_ROAD])
def test_soft_glare_is_not_a_line(row, col, sy, sx, ground):
    image = glare(np.full((480, 640, 3), ground, np.uint8), row, col, sy, sx)
    assert gate.stop_lines(image, CFG) == []


@pytest.mark.parametrize('blur', [2.0, 3.0])
def test_window_reflection_band_is_not_a_line(blur):
    # отражение окна: яркая полоса поперёк с переплётами и размытыми краями
    image = ground_band(np.full((480, 640, 3), REAL_ROAD, np.uint8), 0.35, 0.40, 170, blur,
                        mullions=40)
    assert gate.stop_lines(image, CFG) == []


def test_line_still_found_with_glare_nearby():
    image = road(band(0.5, 0.54), ground=REAL_ROAD, paint=REAL_LINE)
    image = glare(image, 400, 200, 10, 120)
    image = glare(image, 330, 500, 5, 90, amp=120)
    assert gate.stop_line_distance(image, CFG) == pytest.approx(0.5, abs=0.02)


def test_folds_are_not_a_line():
    image = np.full((480, 640, 3), REAL_ROAD, np.uint8)
    xs = np.arange(640)
    for row, period, amp in ((300, 60.0, 12.0), (350, 90.0, 20.0), (260, 45.0, 6.0)):
        ys = (row + amp * np.sin(xs / period)).astype(int)
        for dy in range(3):
            image[ys + dy, xs] = REAL_LINE
    assert gate.stop_lines(image, CFG) == []


def upright(image, left, right, top, bottom, color=RED):
    """Высокий предмет: столбцы left..right на горизонте, рёбра по вертикалям мира (к низу)."""
    f = gate.focal(640, CFG)
    vanish = 240 + f / math.tan(CFG.camera_pitch)
    horizon = 240 - f * math.tan(CFG.camera_pitch)

    def x(u, v):
        return 320 + (u - 320) * (vanish - v) / (vanish - horizon)
    pts = [(x(left, top), top), (x(right, top), top), (x(right, bottom), bottom),
           (x(left, bottom), bottom)]
    cv2.fillConvexPoly(image, np.round(np.array(pts) * 16).astype(np.int32), color, shift=4)
    return image


def boom_frame(closed, image=None):
    image = np.full((480, 640, 3), ROAD, np.uint8) if image is None else image
    if closed:
        image[212:222, 280:380] = RED  # полосы опущенной стрелы чуть ниже горизонта
    else:
        image[60:190, 420:432] = RED  # поднятая стрела справа, выше горизонта
    return image


def state_of(image):
    return gate.boom_state(gate.boom_pixels(image, CFG), CFG)


def test_boom_states():
    assert state_of(boom_frame(True)) == gate.CLOSED
    assert state_of(boom_frame(False)) == gate.OPEN
    view = gate.boom_pixels(np.full((480, 640, 3), ROAD, np.uint8), CFG)
    assert (view.down, view.up, view.bottom) == (0, 0, None)
    assert gate.boom_state(view, CFG) is None


def test_striped_boom_with_flag_is_closed():
    # три красные полосы с белыми промежутками и флажок на конце, пересекающий горизонт
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[214:220, 250:400] = WHITE
    for left in (262, 312, 362):
        image[214:220, left:left + 22] = RED
    image[180:220, 240:250] = RED
    view = gate.boom_pixels(image, CFG)
    assert gate.boom_state(view, CFG) == gate.CLOSED
    assert 0.2 < view.width < 0.4


def test_low_flag_alone_is_not_an_open_boom():
    # из шпильки полосы опущенной стрелы вне сектора, а флажок чуть выше горизонта
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[185:199, 40:52] = RED
    assert state_of(image) is None


def test_red_off_the_lane_is_not_a_closed_boom():
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[230:260, 0:60] = RED
    assert gate.boom_pixels(image, CFG).down == 0


@pytest.mark.parametrize('color', [RED, ORANGE])
def test_tall_objects_are_not_a_closed_boom(color):
    # блок стройки и человек выше камеры: красное (оранжевое) пересекает горизонт
    image = np.full((480, 640, 3), ROAD, np.uint8)
    upright(image, 300, 330, 170, 235, color)  # блок 0.2 м на 1.5 м
    upright(image, 360, 380, 90, 260, color)   # человек
    upright(image, 40, 80, 150, 290, color)    # человек сбоку: рёбра в кадре наклонены
    upright(image, 560, 600, 170, 250, color)  # блок с другой стороны
    view = gate.boom_pixels(image, CFG)
    assert view.down == 0 and gate.boom_state(view, CFG) != gate.CLOSED


def test_person_behind_boom_with_floor_between_keeps_it_closed():
    image = boom_frame(True)
    upright(image, 300, 340, 60, 208)  # ноги человека за стрелой кончаются выше неё в кадре
    assert state_of(image) == gate.CLOSED


def test_boom_hidden_by_person_is_not_open():
    # человек в красном встал перед опущенной стрелой: её не видно, но она не поднята
    image = upright(np.full((480, 640, 3), ROAD, np.uint8), 270, 390, 60, 300)
    view = gate.boom_pixels(image, CFG)
    assert gate.boom_state(view, CFG) == gate.OPEN  # без памяти не отличить
    assert gate.boom_state(view, CFG, cols=(280, 380)) is None
    raised = gate.boom_pixels(boom_frame(False), CFG)
    assert gate.boom_state(raised, CFG, cols=(280, 380)) == gate.OPEN


def test_person_beside_closed_boom_does_not_hide_it():
    image = upright(boom_frame(True), 420, 450, 60, 300)  # судья в красном у стрелы
    assert state_of(image) == gate.CLOSED


def test_raised_boom_with_person_at_its_foot_opens():
    image = upright(boom_frame(False), 200, 230, 150, 320)  # человек выше камеры
    assert state_of(image) == gate.OPEN


def test_camera_noise_on_brown_zone_is_not_a_closed_boom():
    # тёмно-коричневая зона торможения (HSV 17, 150, 78) с шумом камеры: оттенок отдельных
    # пикселей уходит в красный
    rng = np.random.default_rng(3)
    brown = cv2.cvtColor(np.uint8([[[17, 150, 78]]]), cv2.COLOR_HSV2BGR)[0, 0]
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[205:260] = brown
    noisy = np.clip(image + rng.normal(0, 4, image.shape), 0, 255).astype(np.uint8)
    assert gate.red_mask(noisy, CFG)[205:260].sum() > 30  # отдельные красные пиксели есть
    assert state_of(noisy) is None
    boom = np.clip(boom_frame(True) + rng.normal(0, 4, image.shape), 0, 255).astype(np.uint8)
    assert state_of(boom) == gate.CLOSED


def test_small_red_spot_is_not_a_closed_boom():
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[250:262, 310:322] = RED  # узкое красное пятно на полу
    assert state_of(image) is None


def test_line_distance_from_boom_row():
    # нижняя кромка стрелы в 0.55 м от камеры -> линия на line_to_boom ближе
    depression = math.atan((CFG.camera_height - CFG.boom_bottom) / 0.55)
    row = 240 + gate.focal(640, CFG) * math.tan(depression - CFG.camera_pitch)
    d = gate.boom_line_distance(int(row), 480, 640, CFG)
    assert d == pytest.approx(0.55 - CFG.line_to_boom, abs=0.02)


class FakeGate(gate.GateStation):
    """Вместо кадра в obs.image лежит готовый результат measure(): (линия или None, ...)."""

    def measure(self, image):
        line, state, by_boom = image
        return ([] if line is None else [line]), state, by_boom


class Run:
    """Станция, путь и время: шаги с готовыми кадрами."""

    def __init__(self, station, path=0.0):
        self.station, self.path, self.t = station, path, 0.0

    def obs(self, frame, linear=0.09, angular=0.1):
        self.t += 0.1
        return mission.Observation(now=self.t, path=self.path, speed=0.0, lane_linear=linear,
                                   lane_angular=angular, image=frame, image_stamp=self.t)

    def start(self, frame, advance=0.0):
        self.path += advance
        return self.station.should_start(self.obs(frame))

    def step(self, frame, advance=0.0, path=None, **kwargs):
        self.path = self.path + advance if path is None else path
        return self.station.step(self.obs(frame, **kwargs))

    def line(self, at, state=None, advance=0.05):
        """Кадр с неподвижной линией на пути at; робот проехал advance."""
        self.path += advance
        return at - self.path, state, None


def test_gate_starts_on_confirmed_near_line_only():
    run = Run(FakeGate(CFG))
    assert not run.start((1.2, None, None))
    # линия на пути 0.95: подтверждается, когда робот проехал confirm_travel
    results = [run.station.should_start(run.obs(run.line(0.95))) for _ in range(4)]
    assert results == [False, False, False, True]
    assert run.station.line_path == pytest.approx(0.95)


def test_glare_moving_with_robot_is_not_confirmed():
    run = Run(FakeGate(CFG))
    for _ in range(30):
        assert not run.start((0.5, None, None), advance=0.03)
    assert run.station.confirmed is None


def test_glare_drifting_slower_than_robot_is_not_confirmed():
    # отражение далёкого окна: дальность до него уменьшается на десятую часть пути
    run = Run(FakeGate(CFG))
    for i in range(30):
        assert not run.start((0.6 - 0.003 * i, None, None), advance=0.03)


def test_line_seen_while_turning_is_not_confirmed():
    # в повороте шпильки поперёк курса ложится полоса блика, привязанная к полу
    run = Run(FakeGate(CFG))
    for i in range(10):
        run.path += 0.03
        obs = run.obs((0.9 - run.path, None, None))
        obs.yaw = 0.06 * i
        assert not run.station.should_start(obs)
    assert run.station.confirmed is None


def test_line_seen_from_standstill_is_not_confirmed():
    run = Run(FakeGate(CFG))
    for _ in range(10):
        assert not run.start((0.5, None, None))


def test_line_with_glare_flicker_is_confirmed():
    # линию иногда закрывает блик или она не находится
    run = Run(FakeGate(CFG))
    starts = []
    for seen in ('line', 'glare', 'line', 'none', 'line', 'line'):
        frame = run.line(0.9, advance=0.03)
        if seen != 'line':
            frame = (0.3 if seen == 'glare' else None, None, None)
        starts.append(run.station.should_start(run.obs(frame)))
    assert starts == [False] * 5 + [True]
    assert run.station.line_path == pytest.approx(0.9)


def test_gate_starts_on_closed_boom():
    run = Run(FakeGate(CFG))
    assert not run.start((None, gate.CLOSED, None))
    assert run.start((None, gate.CLOSED, None))


def started(run, line=10.6):
    """Подъезд по неподвижной линии на пути line до старта станции по ней."""
    run.path = line - 0.75
    for _ in range(10):
        if run.station.should_start(run.obs(run.line(line, None, 0.03))):
            return
    raise AssertionError('станция не началась')


def test_gate_stops_before_line_waits_and_passes():
    # линия на пути 10.6: стоп за stop_gap до неё
    run = Run(FakeGate(CFG))
    started(run)
    assert run.step(run.line(10.6, gate.CLOSED, 0.01)) == (0.08, 0.1)  # подъезд медленнее
    assert run.step(run.line(10.6, gate.CLOSED, 0.3)) == (0.08, 0.1)
    stop = 10.6 - CFG.stop_gap + 0.005
    assert run.step((10.6 - stop, gate.CLOSED, None), path=stop) == (0.0, 0.0)
    for _ in range(30):
        assert run.step((10.6 - stop, gate.CLOSED, None)) == (0.0, 0.0)
    for _ in range(CFG.open_frames - 1):
        assert run.step((10.6 - stop, gate.OPEN, None)) == (0.0, 0.0)
    assert run.step((10.6 - stop, gate.OPEN, None)) == (0.09, 0.1)
    # под стрелой её не видно: едем, пока передний край не уйдёт на pass_distance за линию
    end = 10.6 + CFG.pass_distance
    assert run.step((None, None, None), path=end - 0.01) == (0.09, 0.1)
    assert run.step((None, None, None), path=end + 0.01) is None


def test_glare_nearer_than_line_does_not_move_the_stop():
    run = Run(FakeGate(CFG))
    started(run)
    # блик в 0.3 м перед роботом едет вместе с ним — точка остановки прежняя
    for _ in range(10):
        run.step((0.3, gate.CLOSED, None), advance=0.01)
    assert run.station.line_path == pytest.approx(10.6)
    assert run.station.phase == gate.APPROACH


class TwoLines(gate.GateStation):
    """Кадр — (путь робота, линии на пути, стрела видна): готовый результат measure()."""

    def measure(self, image):
        here, spots, boom = image
        lines = [p - here for p in spots if 0.1 < p - here < CFG.line_max_distance]
        boom_at = 10.6 + CFG.line_to_boom - here
        if boom and boom_at < 2.5:
            return lines, gate.CLOSED, boom_at - CFG.line_to_boom
        return lines, None, None


def drive(station, frames_path, spots, boom=True, speed_step=0.02):
    """Ехать по шагам station.step, пока не встанет; путь остановки."""
    t, path = 0.0, frames_path
    started = False
    for _ in range(400):
        t += 0.1
        obs = mission.Observation(now=t, path=path, lane_linear=0.2, lane_angular=0.0,
                                  image=(path, spots, boom), image_stamp=t)
        if not started:
            started = station.should_start(obs)
            path += speed_step
            continue
        v, _ = station.step(obs)
        if v == 0.0 and station.phase == gate.WAIT:
            return path
        path += speed_step
    return None


def test_glare_stripe_before_line_is_ignored_while_boom_is_seen():
    # полоса блика поперёк полосы на 0.4 м раньше линии, привязанная к полу (как у складки)
    stop = drive(TwoLines(CFG), 9.2, [10.2, 10.6])
    assert stop == pytest.approx(10.6 - CFG.stop_gap, abs=0.03)


def test_stopped_at_false_line_moves_on_when_boom_shows_it_is_further():
    station = TwoLines(CFG)
    # стрелы не видно (поворот): встаём у полосы блика на 10.0
    stop = drive(station, 9.2, [10.0], boom=False)
    assert stop == pytest.approx(10.0 - CFG.stop_gap, abs=0.03)
    # стрела показалась: линия по ней на 10.6 — подъезжаем к ней
    t, path = 100.0, stop
    for _ in range(200):
        t += 0.1
        obs = mission.Observation(now=t, path=path, lane_linear=0.2, lane_angular=0.0,
                                  image=(path, [10.0, 10.6], True), image_stamp=t)
        v, _ = station.step(obs)
        if v == 0.0 and station.phase == gate.WAIT and path > stop + 0.1:
            break
        path += v * 0.1
    assert path == pytest.approx(10.6 - CFG.stop_gap, abs=0.03)


def test_open_boom_on_approach_means_no_stop():
    run = Run(FakeGate(CFG))
    started(run)
    commands = [run.step(run.line(10.6, gate.OPEN, 0.05)) for _ in range(10)]
    assert all(c in ((0.09, 0.1), (0.08, 0.1)) for c in commands)
    assert commands[-1] == (0.09, 0.1)


def test_open_boom_without_confirmed_line_does_not_pass():
    # поднятое красное (человек в красном) до того, как видна линия: стрела может быть опущена
    run = Run(FakeGate(CFG))
    run.start((None, gate.CLOSED, 0.9))
    run.start((None, gate.CLOSED, 0.9))
    for _ in range(10):
        run.step((None, gate.OPEN, None), advance=0.01)
    assert run.station.phase == gate.APPROACH


def test_red_above_horizon_far_from_line_does_not_count_as_open():
    run = Run(FakeGate(CFG))
    for _ in range(10):
        run.start((None, gate.OPEN, None), advance=0.03)  # человек в красном, линии нет
    started(run)
    assert run.step(run.line(10.6, gate.OPEN, 0.03)) == (0.08, 0.1)
    assert run.station.phase == gate.APPROACH


def test_flicker_does_not_open_and_closed_again_stops():
    run = Run(FakeGate(CFG))
    started(run)
    stop = 10.6 - CFG.stop_gap
    assert run.step((0.15, gate.CLOSED, None), path=stop) == (0.0, 0.0)
    for state in (gate.OPEN, gate.OPEN, None, gate.OPEN, gate.OPEN, gate.OPEN, gate.OPEN):
        assert run.step((0.15, state, None)) == (0.0, 0.0)
    assert run.step((0.15, gate.OPEN, None)) == (0.09, 0.1)
    assert run.step((None, gate.CLOSED, None), advance=0.05) == (0.0, 0.0)


def test_same_frame_is_counted_once():
    run = Run(FakeGate(CFG))
    started(run)
    run.step((0.15, gate.CLOSED, None), path=10.6 - CFG.stop_gap)
    obs = run.obs((0.15, gate.OPEN, None))
    for _ in range(10):
        assert run.station.step(obs) == (0.0, 0.0)


def test_lane_lost_on_approach_stops():
    run = Run(FakeGate(CFG))
    started(run)
    # полосы нет: вперёд не едем, поворот поиска регулятора проходит
    linear, _ = run.step(run.line(10.6, gate.CLOSED, 0.0), linear=0.0)
    assert linear == 0.0


def test_boom_estimate_used_until_line_is_confirmed():
    run = Run(FakeGate(CFG))
    run.start((None, gate.CLOSED, 0.9))
    assert run.start((None, gate.CLOSED, 0.9))
    assert run.station.line_path == pytest.approx(0.9)
    for _ in range(4):
        run.step(run.line(0.75, gate.CLOSED, 0.03))
    run.step((None, gate.CLOSED, 0.2))  # после подтверждения линии оценка по стреле не нужна
    assert run.station.line_path == pytest.approx(0.75)


def test_no_boom_at_line_rearms_and_finds_the_gate_later():
    run = Run(FakeGate(CFG))
    started(run, line=5.0)
    run.step((None, None, None), path=5.0 - CFG.stop_gap)
    assert run.station.phase == gate.WAIT
    waited = 0.0
    while run.step((0.17, None, None)) == (0.0, 0.0):
        waited += 0.1
    # стрелы так и не было: дальше по полосе с её скоростью
    assert waited == pytest.approx(CFG.blind_wait, abs=0.15)
    assert run.station.phase == gate.SEEK
    # та же линия не ловится снова, настоящий шлагбаум дальше — да
    assert run.step(run.line(5.0, None, 0.05)) == (0.09, 0.1)
    run.path = 6.0
    for _ in range(6):
        command = run.step(run.line(6.7, gate.CLOSED, 0.03))
    assert run.station.phase == gate.APPROACH and command == (0.08, 0.1)
    assert run.station.line_path == pytest.approx(6.7)


def test_rearmed_gate_gives_up_after_rearm_path():
    run = Run(FakeGate(CFG))
    started(run, line=5.0)
    run.step((None, None, None), path=5.0 - CFG.stop_gap)
    for _ in range(int(CFG.blind_wait / 0.1) + 1):
        run.step((None, None, None))
    assert run.station.phase == gate.SEEK
    assert run.step((None, None, None), advance=CFG.rearm_path - 0.05) == (0.09, 0.1)
    assert run.step((None, None, None), advance=0.1) is None


def test_closed_boom_at_line_waits_without_limit():
    run = Run(FakeGate(CFG))
    started(run)
    run.step((0.15, gate.CLOSED, None), path=10.6 - CFG.stop_gap)
    for _ in range(int(3 * CFG.blind_wait / 0.1)):
        assert run.step((0.15, None, None)) == (0.0, 0.0)


def waiting(image):
    """Станция с настоящим разбором кадра: подъехали и встали перед опущенной стрелой."""
    run = Run(gate.GateStation(CFG))
    assert not run.start(image)
    assert run.start(image)
    for _ in range(200):
        run.step(image, advance=0.05)
        if run.station.phase == gate.WAIT:
            return run
    raise AssertionError('не доехали до линии')


def test_goes_when_boom_is_gone_but_raised_one_is_not_seen():
    run = waiting(boom_frame(True))
    empty = np.full((480, 640, 3), ROAD, np.uint8)
    steps = int(CFG.clear_wait / 0.1)
    for _ in range(steps - 1):
        assert run.step(empty) == (0.0, 0.0)
    # стрела мелькнула снова: отсчёт сначала
    assert run.step(boom_frame(True)) == (0.0, 0.0)
    for _ in range(steps - 1):
        assert run.step(empty) == (0.0, 0.0)
    for _ in range(3):
        linear, _ = run.step(empty)
    assert linear > 0 and run.station.phase == gate.PASS


def test_base_of_raised_boom_does_not_look_like_closed_one():
    # наклон камеры задан неточно: красное основание поднятой стрелы оказалось ниже горизонта
    run = waiting(boom_frame(True))
    base = np.full((480, 640, 3), ROAD, np.uint8)
    row = np.flatnonzero(gate.red_mask(boom_frame(True), CFG).any(axis=1))[-1]
    base[row - 5:row + 1, 383:387] = RED
    view = gate.boom_pixels(base, CFG)
    assert CFG.open_pixels < view.down < CFG.closed_pixels
    for _ in range(int(CFG.clear_wait / 0.1) + 2):
        linear, _ = run.step(base)
    assert linear > 0


def test_waits_while_person_hides_the_boom():
    run = waiting(boom_frame(True))
    person = upright(np.full((480, 640, 3), ROAD, np.uint8), 200, 460, 60, 300)
    for _ in range(int(3 * CFG.clear_wait / 0.1)):
        assert run.step(person) == (0.0, 0.0)


def test_missing_frames_do_not_count_as_raised_boom():
    run = waiting(boom_frame(True))
    for _ in range(int(3 * CFG.clear_wait / 0.1)):
        assert run.step(None) == (0.0, 0.0)


LIDAR = replace(CFG, flag_lidar=True)


def scan(*objects):
    """Точки лидара: предметы (вперёд, влево, ширина) и стена далеко впереди."""
    rows = [(3.0, y) for y in np.arange(-1.0, 1.0, 0.03)]
    for x, y, width in objects:
        rows += [(x, y + d) for d in np.linspace(-width / 2, width / 2, max(3, int(width / 0.01)))]
    return np.array(rows)


def test_find_flag_takes_narrow_object_in_the_lane():
    x, y = gate.find_flag(scan((0.9, 0.04, 0.05), (0.88, 0.33, 0.04), (0.9, -0.26, 0.05)), LIDAR)
    assert (x, y) == (pytest.approx(0.9), pytest.approx(0.04))
    assert gate.find_flag(scan((0.9, 0.0, 0.3)), LIDAR) is None  # широкий предмет
    assert gate.find_flag(scan((0.9, -0.26, 0.05)), LIDAR) is None  # основание стрелы
    assert gate.find_flag(scan(), LIDAR) is None
    assert gate.find_flag(None, LIDAR) is None


class LidarRun(Run):
    """Подъезд к табличке на пути flag; line — где стоп-линия, None — её не видно."""

    def __init__(self, flag=10.96, line=10.6):
        super().__init__(FakeGate(LIDAR), path=9.6)
        self.flag, self.at = flag, line

    def tick(self, flag=True, color=gate.OPEN, v=0.0):
        self.path += 0.1 * v
        ahead = self.flag - self.path + LIDAR.front_x
        line = None if self.at is None or not 0.1 < self.at - self.path < 0.9 \
            else self.at - self.path
        obs = self.obs((line, color, None), linear=0.2)
        obs.scan_xy = scan((ahead, 0.02, 0.05)) if flag and 0.1 < ahead else scan()
        obs.scan_stamp = self.t
        return obs

    def approach(self, flag=True):
        for _ in range(100):
            if self.station.should_start(self.tick(flag, v=0.2)):
                break
        else:
            raise AssertionError('станция не началась')
        for _ in range(200):
            if self.station.step(self.tick(flag, v=0.08)) == (0.0, 0.0):
                return
        raise AssertionError('не остановились')


@pytest.mark.parametrize('line', [10.6, None])
def test_lidar_flag_holds_robot_whatever_color_says(line):
    # линию может залить блик: тогда место остановки — по табличке
    run = LidarRun(line=line)
    run.approach()
    assert run.path == pytest.approx(10.6 - CFG.stop_gap, abs=0.03)
    # до таблички от лидара больше порога защитного останова 0.35 м
    assert run.flag - run.path + LIDAR.front_x + 0.13 > 0.6
    for _ in range(100):
        assert run.station.step(run.tick()) == (0.0, 0.0)
    for _ in range(LIDAR.flag_open_scans - 1):
        assert run.station.step(run.tick(flag=False)) == (0.0, 0.0)
    assert run.station.step(run.tick()) == (0.0, 0.0)  # мелькнула: отсчёт сначала
    for _ in range(LIDAR.flag_open_scans):
        linear, _ = run.station.step(run.tick(flag=False, color=gate.CLOSED))
    assert linear > 0 and run.station.phase == gate.PASS
    # опустили снова — встаём
    run.station.step(run.tick())
    assert run.station.phase == gate.WAIT


def test_lidar_person_before_flag_is_not_an_open_boom():
    run = LidarRun()
    run.approach()
    for _ in range(50):
        obs = run.tick(flag=False)
        obs.scan_xy = scan((0.4, 0.1, 0.12))
        assert run.station.step(obs) == (0.0, 0.0)


def test_lidar_line_without_flag_waits_and_goes_on():
    run = LidarRun()
    run.approach(flag=False)
    for _ in range(int(CFG.blind_wait / 0.1) - 2):
        assert run.station.step(run.tick(flag=False)) == (0.0, 0.0)
    for _ in range(4):
        run.station.step(run.tick(flag=False))
    assert run.station.phase == gate.SEEK


def test_bad_gate_config_rejected():
    with pytest.raises(ValueError):
        gate.GateConfig(stop_gap=0.9).validate()
    with pytest.raises(ValueError):
        gate.GateConfig(open_pixels=40).validate()
    with pytest.raises(ValueError):
        gate.GateConfig(line_margin=(0.06, 0.02)).validate()
    with pytest.raises(ValueError):
        gate.GateConfig(confirm_frames=0).validate()


def teal_frame(rows):
    image = np.full((480, 640, 3), ROAD, np.uint8)
    image[480 - rows:] = TEAL
    return image


def test_zone_fraction():
    cfg = finish.FinishConfig()
    assert finish.zone_fraction(teal_frame(120), cfg) == pytest.approx(1.0)
    assert finish.zone_fraction(teal_frame(0), cfg) == 0.0
    side = np.full((480, 640, 3), ROAD, np.uint8)
    side[200:480, :150] = TEAL  # зона сбоку, как от шлагбаума
    assert finish.zone_fraction(side, cfg) == 0.0


def finish_run(cfg, frames, step=0.1):
    """Пройти FINISH по кадрам; вернуть путь, на котором станция закончилась."""
    station = finish.FinishStation(cfg)
    run = Run(station, path=5.0)
    assert run.start(frames[0])
    for frame in frames:
        if run.step(frame, advance=step) is None:
            return run.path - 5.0
    return None


def test_finish_stops_after_teal():
    cfg = finish.FinishConfig(min_path=1.0, stop_after=0.3, max_path=3.0)
    frames = [teal_frame(0)] * 15 + [teal_frame(100)] * 20
    # бирюза с пути 1.6, второй кадр подряд на 1.7
    assert finish_run(cfg, frames) == pytest.approx(1.7 + 0.3, abs=0.11)


def test_finish_ignores_teal_before_min_path():
    cfg = finish.FinishConfig(min_path=1.0, stop_after=0.3, max_path=3.0)
    frames = [teal_frame(100)] * 5 + [teal_frame(0)] * 12 + [teal_frame(100)] * 20
    assert finish_run(cfg, frames) == pytest.approx(1.9 + 0.3, abs=0.11)


def test_finish_falls_back_to_path():
    cfg = finish.FinishConfig(min_path=1.0, stop_after=0.3, max_path=2.0)
    assert finish_run(cfg, [teal_frame(0)] * 40) == pytest.approx(2.0, abs=0.11)


def test_gate_then_finish_ends_attempt():
    gate_station = FakeGate(CFG)
    fin = finish.FinishStation(finish.FinishConfig(min_path=0.5, stop_after=0.2, max_path=2.0))
    m = mission.Mission(mission.MissionConfig(), [gate_station, fin], state='GATE')
    run = Run(gate_station)
    run.path = 0.0
    for _ in range(40):
        m.path = run.path
        m.step(run.obs(run.line(0.8, gate.OPEN if run.path > 0.1 else None, 0.0)))
        run.path += 0.05
    assert m.state == 'FINISH'
    for _ in range(40):
        run.path += 0.05
        m.path = run.path
        m.step(run.obs(teal_frame(100)))
    assert m.state == mission.DONE
    assert m.step(run.obs(teal_frame(100))) == (0.0, 0.0)
