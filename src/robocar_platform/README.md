# robocar_platform

Прослойка между нашим защитным остановом (`safety_gate`) и `robocar_runtime` 0.1.1 (контракт r6)
на реальном robocar и имитация runtime для симулятора.

## Зачем

Runtime r6 принимает `/cmd_vel` только после `/robocar/enable_control`, а enable проходит
только при Rover в Guided, Arm, с разрешённой Safety и свежими данными. Нулевая команда или
пауза дольше 0.3 с завершает сессию: runtime шлёт в Rover один ноль и просит Hold. Для
следующего пуска нужны Guided и новый enable. Наш стек останавливается нулём пять раз за
заезд (светофор, зона торможения, парковка, шлагбаум, финиш), и после четырёх из них робот
должен сам поехать дальше. Прослойка делает переключения режима и enable вместо оператора.
Скорость при остановке остаётся нулевой, подмены нуля малой скоростью нет.

## Узел `platform`

```
safety_gate -> cmd_vel_safe -> platform -> /cmd_vel -> robocar_runtime -> /ap/cmd_vel
```

| Вход | Тип | Назначение |
|---|---|---|
| `cmd_vel_safe` | TwistStamped | команда после защиты |
| `safety/stop_reason` | String | `ok` или причина останова защитой |
| `mission/state` | String | состояние стейт-машины |
| `/ap/status` | ardupilot_msgs/Status | режим, Arm, Safety, failsafe |

| Выход | Тип | Назначение |
|---|---|---|
| `cmd_vel` | TwistStamped | команда для runtime: `base_link`, свежая метка, только `linear.x` и `angular.z` |
| `platform/status` | String | состояние прослойки, 20 Гц |
| `platform/resume` | сервис Trigger | оператор разрешает ехать после блокировки |

Клиенты: `/ap/mode_switch` (ModeSwitch), `/robocar/enable_control` (SetBool).

Логика без ROS — `session.py`, узел — `node.py`.

### Пересылка

- Ненулевая команда в активной сессии уходит в runtime с новой меткой времени.
- Команда с меткой старше 0.3 с не пересылается (свежая метка на старой команде обманула бы
  сторож runtime).
- Ноль пересылается один раз: это штатная остановка runtime. Следующие нули не идут.
- Команда с чужим `frame_id`, лишними компонентами или не числом останавливает сессию и
  блокирует прослойку.

### Причина остановки

| Причина | Как определяется | Что дальше |
|---|---|---|
| `planned` | ноль при `stop_reason == ok`, стейт-машина не в `RUNUP`/`CRUISE` | возобновление |
| `lane_lost` | ноль при `stop_reason == ok` в `RUNUP`/`CRUISE` | возобновление (`resume_after_lane_loss`) |
| `protection` | ноль при `stop_reason != ok` | ждать оператора (`resume_after_protection`) |
| сессию завершил не наш ноль | в `/ap/status` Rover вышел из Guided, Disarm, Safety, failsafe или статус пропал | всегда ждать оператора |

`safety_gate` публикует причину сразу после команды, а стейт-машина — состояние после
команды, поэтому решает последняя причина до нуля или первая после него, а состояния
учитываются за всё время остановки.

Защита, сработавшая уже во время плановой стоянки (робот и так стоит), возобновление не
блокирует: ненулевая команда пройдёт через `safety_gate` только когда все его проверки
снова в порядке.

Потеря полосы. Регулятор полосы даёт ноль, если полосы нет дольше `lost_hold` (0.25 с),
защита при этом `ok`. По умолчанию прослойка после такой остановки возобновляет движение:
защита не срабатывала, робот стоит и не едет вслепую, а команда появится только когда
регулятор снова увидит полосу. Без этого любая короткая потеря полосы заканчивала бы
попытку. Внутри станций (`GATE`, `PARKING`, `FINISH`) потеря полосы по `mission/state` не
отличается от плановой остановки и считается плановой.

### Цикл возобновления

Запускается, когда после остановки пришла ненулевая команда:

1. `WAIT_HOLD` — в `/ap/status` Rover в Hold (4) не меньше `hold_dwell`. Если Hold нет дольше
   `hold_timeout`, прослойка сама вызывает `/ap/mode_switch {mode: 4}`.
2. `SWITCHING` — `/ap/mode_switch {mode: 15}`, ответ `status: true, curr_mode: 15`.
3. `WAIT_GUIDED` — в `/ap/status` Guided не меньше `guided_dwell` (enable проверяет статус,
   который видит runtime).
4. `ENABLING` — `/robocar/enable_control {data: true}`. При успехе `ACTIVE`, команды идут.

Отказ или тайм-аут на любом шаге — повтор цикла с собственным запросом Hold, всего
`max_attempts` попыток, потом `BLOCKED` и Rover возвращается в Hold. Если во время цикла
снова пришёл ноль, цикл отменяется и Rover возвращается в Hold. Enable во время активной
сессии прослойка не вызывает: runtime от этого завершает сессию.

Прослойка не делает Arm, не трогает Safety и не выбирает Guided, если Rover в Disarm, Safety
не разрешена, есть failsafe или оператор выбрал режим кроме Hold и Guided.

### Блокировка

В `BLOCKED` прослойка ничего не шлёт и ждёт оператора. Причина — в логе и в
`platform/status`. Оператор проверяет робота, оставляет Rover в Arm и Hold и вызывает

```
ros2 service call /platform/resume std_srvs/srv/Trigger '{}'
```

После этого первая ненулевая команда стека запускает обычный цикл. Чтобы робот точно не
поехал, оператор делает Disarm или запрещает Safety: в этих состояниях прослойка Guided не
выбирает.

## Порядок действий оператора на роботе

Agent, драйвер лидара, камера и `robocar_runtime` запущены по руководству
(`bringup.launch.py ap_estimator_verified:=true` после проверки оценки).

1. Поставить робота на старт, светофор красный.
2. Разрешить выходы Safety (кнопка светится постоянно), пока робот в Disarm.
3. Проверить готовность в Guided, как в руководстве:

   ```
   ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 15}'
   ros2 service call /ap/prearm_check std_srvs/srv/Trigger '{}'
   ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: true}'
   ros2 service call /robocar/check_ready std_srvs/srv/Trigger '{}'
   ```

   `check_ready` должен вернуть `success=True`. Enable руками не вызывать.
4. Перевести Rover в Hold и убедиться, что в статусе `armed=true, flying=true, mode=4`:

   ```
   ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 4}'
   ros2 topic echo /ap/status ardupilot_msgs/msg/Status --once --qos-reliability best_effort
   ```

5. Запустить стек:

   ```
   ros2 launch robocar_bringup robocar_lane.launch.py platform:=robot
   ```

   В логе стейт-машины `состояние WAIT_GREEN`, в `platform/status` — `STOPPED initial`.
6. На зелёный стейт-машина даёт команду, прослойка сама выполняет Guided и enable (в логе
   `Hold подтверждён, запрашиваю Guided`, `Guided подтверждён, запрашиваю enable`,
   `управление разрешено`). Дальше оператор не вмешивается.
7. После финиша робот стоит в Hold. Завершение по руководству: Disarm, Hold, запретить Safety.

Аварийная остановка: Disarm, кнопка Safety или питание. Если оператор сам выберет Hold во
время движения, прослойка это увидит и перейдёт в `BLOCKED`; но во время плановой стоянки
Rover и так в Hold, поэтому там для отмены нужен Disarm или Safety.

`platform:=robot` включает `use_sim_time:=false`: runtime сверяет метку команды с системными
часами.

## Параметры (`robocar.yaml`, секция `robocar_platform`)

| Параметр | По умолчанию | Смысл |
|---|---|---|
| `resume_after_protection` | false | возобновлять после остановки защитой |
| `resume_after_lane_loss` | true | возобновлять после потери полосы |
| `max_command_age` | 0.3 | предел возраста входной команды, с |
| `status_timeout` | 1.5 | `/ap/status` старше считается пропавшим, с |
| `hold_timeout` | 1.0 | сколько ждать Hold до собственного запроса, с |
| `hold_dwell` / `guided_dwell` | 0.2 / 0.1 | сколько режим должен держаться в статусе, с |
| `guided_timeout`, `service_timeout` | 1.0 | ожидание Guided в статусе и ответа сервиса, с |
| `retry_delay`, `max_attempts` | 0.3, 3 | пауза между попытками и их число |
| `motion_timeout` | 0.5 | нет ненулевых команд дольше — цикл отменяется, с |

## Имитация runtime для симулятора (`fake_runtime`)

Только для симулятора. `fake_core.py` повторяет сессию r6 по исходнику `robocar_runtime` 0.1.1:
enable только при Rover Arm + Guided + Safety и свежих `/ap/status`, `/odom`, `/scan`; ноль,
пауза команд 0.3 с, неверная команда или потеря готовности завершают сессию одним нулём и
запросом Hold; до подтверждения Hold enable не проходит; повторный enable в активной сессии
её завершает; выход ограничен и разгоняется как в r6, шаг сторожа 0.1 с. Rover имитируется
в нужном объёме: режим, Arm, Safety, `/ap/status` при изменении (сверка раз в 0.1 с) и раз в
0.5 с без изменений, остановка в Hold и через 3 с без команд в Guided.

Не имитируются одометрия runtime, сопоставление часов `/ap/time`, флаг
`ap_estimator_verified`, проверка `frame_id` скана и задержки связи с Pixhawk.

```
safety_gate -> cmd_vel_safe -> platform -> fake/cmd_vel -> fake_runtime -> /sim/cmd_vel
```

Адаптер симулятора `cmd_vel_adapter` слушает `/cmd_vel` и без входа ничего не публикует,
поэтому в режиме имитации в `/cmd_vel` никто не пишет, а в `/sim/cmd_vel` пишет только
`fake_runtime`. Сервисы и топики как на роботе: `/ap/status`, `/ap/cmd_vel`,
`/ap/mode_switch`, `/ap/arm_motors`, `/ap/prearm_check`, `/robocar/enable_control`,
`/robocar/check_ready`.

Параметры в секции `fake_runtime`: `max_linear` 0.1, `max_angular` 0.3, `accel_linear` 0.25,
`accel_angular` 0.75, `command_timeout` 0.3, начальное состояние Rover (`initial_mode` 4,
`initial_armed`, `safety_released`).

## Запуск

```
ros2 launch robocar_bringup robocar_lane.launch.py platform:=sim     # как раньше, напрямую
ros2 launch robocar_bringup robocar_lane.launch.py platform:=fake    # прослойка + имитация r6
ros2 launch robocar_bringup robocar_lane.launch.py platform:=fake runtime_limits:=sim
ros2 launch robocar_bringup robocar_lane.launch.py platform:=robot   # прослойка + runtime
```

`runtime_limits:=sim` заменяет пределы имитации на пределы адаптера симулятора (0.40 м/с,
1.25 рад/с) и разгон привода симулятора (0.5 м/с², 2.5 рад/с²): проверяется только логика
сессий, без ограничений r6.

## ardupilot_msgs

Узлам нужны `ardupilot_msgs/msg/Status` и `ardupilot_msgs/srv/ModeSwitch`, имитации ещё
`ArmMotors`. На роботе это пакет из рабочего пространства ArduPilot. В ROS 2 Lyrical
бинарного пакета нет, поэтому в рабочем пространстве симулятора на ПК лежит копия
определений из ArduPilot без изменений (тег `Rover-4.7.2`,
`Tools/ros2/ardupilot_msgs`): `~/awN/src/sim_stubs/ardupilot_msgs`. В этот репозиторий
копия не входит, чтобы на роботе она не подменила настоящий пакет.

## Тесты

```
colcon test --packages-select robocar_platform --event-handlers console_direct+
```

`test_session.py` — логика прослойки, `test_fake_runtime.py` — сценарии из тестов r6 против
имитации и замкнутая пара прослойка + имитация.
