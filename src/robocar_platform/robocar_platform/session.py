"""Сессия управления robocar_runtime r6 без ROS: остановка и цикл Hold -> Guided -> enable."""

from collections import namedtuple
from dataclasses import dataclass
import math

# режимы Rover и тип аппарата из ardupilot_msgs/Status
HOLD = 4
GUIDED = 15
ROVER = 1

# состояния прослойки
STOPPED = 'STOPPED'          # сессии нет, жду ненулевую команду
WAIT_HOLD = 'WAIT_HOLD'      # жду Hold в /ap/status
SWITCHING = 'SWITCHING'      # отправлен запрос Guided
WAIT_GUIDED = 'WAIT_GUIDED'  # жду Guided в /ap/status
ENABLING = 'ENABLING'        # отправлен enable_control
RETRY = 'RETRY'              # пауза перед повтором
ACTIVE = 'ACTIVE'            # команды пересылаются
BLOCKED = 'BLOCKED'          # жду оператора
RESUMING = (WAIT_HOLD, SWITCHING, WAIT_GUIDED, ENABLING, RETRY)

# причины остановки
INITIAL = 'initial'          # сессий ещё не было
PLANNED = 'planned'          # ноль от стейт-машины (светофор, торможение, парковка, шлагбаум)
LANE_LOST = 'lane_lost'      # ноль от регулятора полосы
PROTECTION = 'protection'    # ноль от safety_gate
OPERATOR = 'operator'        # оператор снял блокировку

# состояния стейт-машины, в которых робота ведёт регулятор полосы: ноль здесь — потеря полосы
LANE_STATES = ('RUNUP', 'CRUISE')
OK = 'ok'

# действия для узла
FORWARD = 'forward'          # (FORWARD, linear, angular)
MODE = 'mode'                # (MODE, режим, эпоха)
ENABLE = 'enable'            # (ENABLE, эпоха)
LOG = 'log'                  # (LOG, уровень, текст)

Status = namedtuple('Status', 'vehicle_type armed mode flying failsafe')


@dataclass(frozen=True)
class SessionConfig:
    # после остановки защитой (камера, скан, препятствие, таймаут команды) ждать оператора
    resume_after_protection: bool = False
    # после потери полосы ехать дальше, когда регулятор снова даёт команду
    resume_after_lane_loss: bool = True
    # проверки runtime: метка команды не старше 0.3 с, может опережать часы на 0.05 с
    max_command_age: float = 0.3
    future_tolerance: float = 0.05
    # /ap/status без изменений приходит раз в 0.5 с; runtime считает его свежим 1.5 с
    status_timeout: float = 1.5
    # сколько ждать Hold после остановки; потом прослойка сама просит Hold
    hold_timeout: float = 1.0
    # Hold и Guided должны продержаться в статусе, чтобы их успел увидеть и runtime
    hold_dwell: float = 0.2
    guided_dwell: float = 0.1
    guided_timeout: float = 1.0
    service_timeout: float = 1.0
    retry_delay: float = 0.3
    max_attempts: int = 3
    # ненулевых команд нет дольше — возобновление отменяется
    motion_timeout: float = 0.5
    # сколько ждать /safety/stop_reason после остановки
    reason_timeout: float = 1.0

    def validate(self):
        values = (self.max_command_age, self.status_timeout, self.hold_timeout,
                  self.guided_timeout, self.service_timeout, self.motion_timeout,
                  self.reason_timeout)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('тайм-ауты должны быть конечными и положительными')
        values = (self.future_tolerance, self.hold_dwell, self.guided_dwell, self.retry_delay)
        if not all(math.isfinite(v) and v >= 0 for v in values):
            raise ValueError('выдержки должны быть неотрицательными')
        if self.max_command_age > 0.3:
            raise ValueError('runtime не принимает команды старше 0.3 с')
        if self.max_attempts < 1:
            raise ValueError('max_attempts должен быть не меньше 1')


def command_problem(values, frame_id):
    """Почему runtime отвергнет команду ('' — команда годится)."""
    # values = (linear.x, linear.y, linear.z, angular.x, angular.y, angular.z)
    if frame_id != 'base_link':
        return f'frame_id {frame_id!r}, нужен base_link'
    if not all(math.isfinite(v) for v in values):
        return 'нечисловая команда'
    if any(abs(values[i]) > 1e-8 for i in (1, 2, 3, 4)):
        return 'заданы компоненты кроме linear.x и angular.z'
    return ''


class Session:

    def __init__(self, cfg):
        cfg.validate()
        self.cfg = cfg
        self.state = STOPPED
        self.cause = INITIAL
        self.detail = ''
        self.status = None
        self.status_time = None
        # с какого времени статус непрерывно показывает Hold и Guided
        self.hold_since = None
        self.guided_since = None
        self.reason = None
        self.mission_state = None
        # после нуля, завершившего сессию: причина станет ясна по следующему stop_reason
        self.await_reason = False
        self.stop_time = None
        self.stop_states = set()
        # эпоха растёт при каждой смене шага: ответы сервисов из прошлых шагов отбрасываются
        self.epoch = 0
        self.attempt = 0
        self.since = 0.0
        self.resume_started = None
        self.hold_requested = False
        self.touched = False
        self.last_motion = None
        self.last_stale_warning = None
        self.resumes = 0
        self.actions = []

    # --- входы -----------------------------------------------------------------------------

    def on_command(self, now, values, frame_id, age):
        """Команда после защиты; values — шесть компонент Twist, age — возраст метки."""
        problem = command_problem(values, frame_id)
        if problem:
            self._fault(now, 'неверная команда стека: ' + problem)
        elif not -self.cfg.future_tolerance <= age <= self.cfg.max_command_age:
            # устаревшую команду нельзя пересылать со свежей меткой
            if self.last_stale_warning is None or now - self.last_stale_warning >= 1.0:
                self.last_stale_warning = now
                self._log('warning', f'команда пропущена: возраст метки {age:.3f} с '
                          f'(предел {self.cfg.max_command_age:.3f} с)')
        elif values[0] == 0.0 and values[5] == 0.0:
            self._on_zero(now)
        else:
            self._on_motion(now, values[0], values[5])
        return self._flush()

    def on_stop_reason(self, now, reason):
        self.reason = reason
        if self.await_reason:
            self.await_reason = False
            if reason != OK:
                self._protection(now, reason)
            else:
                # плановая остановка или потеря полосы: уточняется по состояниям
                # стейт-машины к моменту возобновления
                self._log('info', 'остановка без срабатывания защиты, сессия runtime '
                          'завершена нулём')
        return self._flush()

    def on_mission_state(self, state):
        self.mission_state = state
        if self.state == STOPPED and self.stop_time is not None:
            self.stop_states.add(state)

    def on_status(self, now, status):
        self.status = status
        self.status_time = now
        if status.mode != HOLD:
            self.hold_since = None
        elif self.hold_since is None:
            self.hold_since = now
        if status.mode != GUIDED:
            self.guided_since = None
        elif self.guided_since is None:
            self.guided_since = now
        self._advance(now)
        return self._flush()

    def on_mode_result(self, now, epoch, mode, ok, curr_mode, error=''):
        """Ответ /ap/mode_switch на запрос (MODE, mode, epoch)."""
        if mode == HOLD:
            if not ok or curr_mode != HOLD:
                self._log('warning', f'запрос Hold не выполнен: {error or curr_mode}')
        elif epoch == self.epoch and self.state == SWITCHING:
            if ok and curr_mode == GUIDED:
                self._enter(now, WAIT_GUIDED)
                self._advance(now)
            else:
                self._fail(now, f'Rover не перешёл в Guided ({error or curr_mode})')
        return self._flush()

    def on_enable_result(self, now, epoch, ok, message):
        """Ответ /robocar/enable_control на запрос (ENABLE, epoch)."""
        if epoch == self.epoch and self.state == ENABLING:
            if ok:
                self._enter(now, ACTIVE)
                self.resumes += 1
                self._log('info', f'управление разрешено за {now - self.resume_started:.2f} с '
                          f'(попытка {self.attempt}), пересылаю команды')
            else:
                self._fail(now, 'enable отклонён: ' + message)
        return self._flush()

    def operator_resume(self, now):
        """Оператор разрешил ехать дальше после блокировки."""
        if self.state != BLOCKED:
            return False
        self._enter(now, STOPPED)
        self.cause = OPERATOR
        self.detail = ''
        self.await_reason = False
        self._log('info', 'оператор снял блокировку, жду команду движения')
        return True

    def tick(self, now):
        if self.state == STOPPED and self.await_reason \
                and now - self.stop_time > self.cfg.reason_timeout:
            self.await_reason = False
            self._block(now, 'нет /safety/stop_reason, причина остановки неизвестна')
        self._advance(now)
        return self._flush()

    def shutdown(self):
        """Команда при завершении узла: активная сессия закрывается нулём."""
        return [(FORWARD, 0.0, 0.0)] if self.state == ACTIVE else []

    @property
    def text(self):
        """Строка для топика статуса."""
        if self.state == STOPPED:
            return f'{STOPPED} {self.cause or self._soft_cause()}'
        if self.state == BLOCKED:
            return f'{BLOCKED} {self.detail}'
        if self.state in RESUMING:
            return f'{self.state} {self.attempt}/{self.cfg.max_attempts}'
        return self.state

    # --- остановка и причина ---------------------------------------------------------------

    def _on_zero(self, now):
        if self.state == ACTIVE:
            # один ноль — штатная остановка runtime: он шлёт ноль в Rover и просит Hold
            self._emit(FORWARD, 0.0, 0.0)
            self._enter(now, STOPPED)
            self.stop_time = now
            self.cause = None
            self.detail = ''
            self.stop_states = {self.mission_state} if self.mission_state else set()
            # safety_gate публикует причину сразу после команды: решает либо последняя
            # причина до нуля, либо первая после него
            if self.reason not in (None, OK):
                self._protection(now, self.reason)
            else:
                self.await_reason = True
        elif self.state in RESUMING:
            self._abort(now, 'снова пришла команда стоп')

    def _protection(self, now, reason):
        self.cause = PROTECTION
        self.detail = reason
        if self.cfg.resume_after_protection:
            self._log('warning', f'остановка защитой ({reason}), возобновление разрешено')
        else:
            self._block(now, f'остановка защитой ({reason})')

    def _soft_cause(self):
        """Плановая остановка или потеря полосы — по состояниям стейт-машины за остановку."""
        if any(s not in LANE_STATES for s in self.stop_states):
            return PLANNED
        return LANE_LOST

    def _fault(self, now, detail):
        if self.state == BLOCKED and self.detail == detail:
            return
        if self.state == ACTIVE:
            self._emit(FORWARD, 0.0, 0.0)
        elif self.state in RESUMING and self.touched:
            self._request_hold()
        self._block(now, detail)

    def _block(self, now, detail):
        self._enter(now, BLOCKED)
        self.detail = detail
        self._log('error', f'{detail}: сам не возобновляю, нужен оператор '
                  '(Hold, проверка, сервис platform/resume)')

    # --- возобновление ---------------------------------------------------------------------

    def _on_motion(self, now, linear, angular):
        self.last_motion = now
        if self.state == ACTIVE:
            self._emit(FORWARD, linear, angular)
        elif self.state == STOPPED and not self.await_reason:
            if self.cause is None:
                self.cause = self._soft_cause()
            if self.cause == LANE_LOST and not self.cfg.resume_after_lane_loss:
                self._block(now, 'остановка из-за потери полосы')
                return
            self.attempt = 1
            self.resume_started = now
            self.touched = False
            self._log('info', f'нужно движение после остановки ({self.cause}): жду Hold')
            self._wait_hold(now, own_request=False)

    def _wait_hold(self, now, own_request):
        self._enter(now, WAIT_HOLD)
        self.hold_requested = own_request
        if own_request:
            self._request_hold()
        self._advance(now)

    def _request_hold(self):
        # новый Hold должен появиться в статусе после запроса
        self.hold_since = None
        self.touched = True
        self._emit(MODE, HOLD, self.epoch)

    def _fresh_status(self, now):
        if self.status is None or now - self.status_time > self.cfg.status_timeout:
            return None
        return self.status

    @staticmethod
    def _rover_problem(status):
        """Почему Rover не готов к управлению (режим не проверяется)."""
        if status.vehicle_type != ROVER:
            return 'vehicle_type не Rover'
        if not status.armed:
            return 'Rover в Disarm'
        if not status.flying:
            return 'выходы Safety не разрешены'
        if status.failsafe:
            return f'failsafe {list(status.failsafe)}'
        return ''

    def _advance(self, now):
        """Шаг по времени и статусу."""
        cfg = self.cfg
        if self.state in RESUMING and now - self.last_motion > cfg.motion_timeout:
            self._abort(now, 'команды движения прекратились')
            return
        status = self._fresh_status(now)
        waited = now - self.since
        if self.state in (WAIT_HOLD, WAIT_GUIDED) and status is not None:
            problem = self._rover_problem(status)
            if not problem and status.mode not in (HOLD, GUIDED):
                problem = f'режим Rover {status.mode} выбран не прослойкой'
            if problem:
                if self.touched:
                    self._request_hold()
                self._block(now, problem)
                return
        if self.state == WAIT_HOLD:
            if status is not None and status.mode == HOLD and self.hold_since is not None \
                    and now - self.hold_since >= cfg.hold_dwell:
                self._enter(now, SWITCHING)
                self.touched = True
                self._emit(MODE, GUIDED, self.epoch)
                self._log('info', 'Hold подтверждён, запрашиваю Guided')
            elif waited > cfg.hold_timeout:
                if status is not None and not self.hold_requested:
                    # runtime не перевёл Rover в Hold (или Guided выбрал оператор до старта)
                    self.hold_requested = True
                    self.since = now
                    self._request_hold()
                    self._log('warning', f'Hold не подтверждён за {waited:.2f} с, '
                              'запрашиваю Hold сам')
                else:
                    self._fail(now, 'нет свежего /ap/status' if status is None else
                               'Hold не подтверждён в /ap/status')
        elif self.state == SWITCHING:
            if waited > cfg.service_timeout:
                self._fail(now, 'нет ответа /ap/mode_switch')
        elif self.state == WAIT_GUIDED:
            if status is not None and status.mode == GUIDED and self.guided_since is not None \
                    and now - self.guided_since >= cfg.guided_dwell:
                self._enter(now, ENABLING)
                self._emit(ENABLE, self.epoch)
                self._log('info', 'Guided подтверждён, запрашиваю enable')
            elif waited > cfg.guided_timeout:
                self._fail(now, 'Guided не подтверждён в /ap/status')
        elif self.state == ENABLING:
            if waited > cfg.service_timeout:
                self._fail(now, 'нет ответа /robocar/enable_control')
        elif self.state == RETRY:
            if waited >= cfg.retry_delay:
                self._wait_hold(now, own_request=True)
        elif self.state == ACTIVE:
            # сессию мог завершить runtime (пауза команд, устаревшие данные) или оператор
            problem = 'нет свежего /ap/status' if status is None else \
                self._rover_problem(status)
            if not problem and status.mode != GUIDED:
                problem = f'Rover вышел из Guided в режим {status.mode}'
            if problem:
                self._emit(FORWARD, 0.0, 0.0)
                self._block(now, 'сессия прервана не прослойкой: ' + problem)

    def _fail(self, now, why):
        self._log('warning', f'попытка {self.attempt} из {self.cfg.max_attempts}: {why}')
        if self.attempt >= self.cfg.max_attempts:
            if self.touched:
                self._request_hold()
            self._block(now, 'возобновление не удалось: ' + why)
        else:
            self.attempt += 1
            self._enter(now, RETRY)

    def _abort(self, now, why):
        if self.touched:
            self._request_hold()
        self._enter(now, STOPPED)
        self._log('info', 'возобновление отменено: ' + why)

    # --- служебное -------------------------------------------------------------------------

    def _enter(self, now, state):
        self.state = state
        self.epoch += 1
        self.since = now

    def _emit(self, *action):
        self.actions.append(action)

    def _log(self, level, text):
        self.actions.append((LOG, level, text))

    def _flush(self):
        actions, self.actions = self.actions, []
        return actions
