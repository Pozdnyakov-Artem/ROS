# Скрипты для настоящего robocar

Запускаются на Orange Pi из `~/team_ws/src/team/tools/robot/`. Нужны Agent, лидар и
`robocar_runtime` из руководства курса и собранный `~/team_ws`.

| Скрипт | Что делает |
|---|---|
| `robot_up.sh` | tmux `robot`: Agent (`/dev/ttyS3`), лидар C1 (`/dev/ttyS0`), runtime, окно `control` с набранной командой стека |
| `ap_profile.sh show` | читает параметры Pixhawk: EKF, origin, привод, реле, энкодеры (ничего не меняет) |
| `ap_profile.sh ekf` | EKF без GPS и origin площадки по разделу «Первичная настройка EKF и origin» |
| `ap_profile.sh drive` | профиль привода по разделу «Прямолинейный пуск на стенде» |
| `ap_profile.sh steer FF P I` | регулятор угловой скорости Pixhawk, печатает прежние и новые значения |
| `ap_profile.sh wenc` | масштаб энкодеров эталонного робота (3438, 0.0425 м) |
| `push_test.py` | проверка энкодеров: робота толкают рукой, печатается путь по `/odom` |
| `bench_test.py [all]` | стенд: Guided, prearm, Arm, импульс 0.1 м/с 2 с (с `all` — ещё назад и повороты) |
| `arm.sh` / `arm.sh off` | вооружить перед заездом / снять вооружение и Hold |
| `mavlink_usb.py` | MAVLink по кабелю Micro-USB: параметры, `outputs` (ШИМ на MAIN), `motortest` |
| `track_capture.sh СЕК N` | запись камеры без ROS в `~/calib_frames/<время>/` (каждый N-й кадр в jpg) |
| `deploy.sh` (с ноутбука) | новый код на робота, сборка и проверка, что она новая |
| `fetch_runs.sh` (с ноутбука) | скачать записи заездов кадрами и журналом, с продолжением после обрыва |
| `lane_run.sh look` / `lane_run.sh СЕК` | кадр без движения / езда по полосе с записью; `MODE=race` — полный заезд, `MODE=race,from_construction` (`from_parking`, `from_gate`) — с середины трассы |
| `lidar_look.py` | что видит лидар: расстояния в четыре стороны, коридор защиты, нашлись ли блоки стройки |
| `frames.sh` (с ноутбука) | забрать кадры `track_capture.sh` и прогнать по ним все детекторы |
| `cam_controls.py` / `cam_controls.py auto` | подобрать постоянные баланс белого и выдержку камеры / вернуть автоматику |
| `cam_calib.py` | калибровка камеры по доске 9×6 / 25 мм из кадров `track_capture.sh` (доску держать в руках перед камерой) |
| `ap_log.py` | разбор журнала Pixhawk `*.BIN`: режимы, сообщения, ШИМ моторов (RCOU), газ (THR) |

План выхода на трассу — [TRACK_DAY.md](TRACK_DAY.md).

## Порядок первой проверки

1. `tools/robot/robot_up.sh`; `ros2 topic hz /scan` (~10 Гц), `/ap/status` приходит.
2. `tools/robot/ap_profile.sh show > ~/ap_before.txt` — сохранить, что было.
3. `tools/robot/ap_profile.sh ekf`, затем `sudo systemctl poweroff -i` и выключить/включить
   питание (origin и EKF применяются после перезагрузки Pixhawk). Снова `robot_up.sh` и
   `ros2 topic echo /ap/gps_global_origin/filtered --once --qos-reliability best_effort`.
4. Safety мигает, `python3 tools/robot/push_test.py 40` и толкнуть робота вперёд на 1 м по
   рулетке. Ждём путь около +1.00 м. Сильно другое — `ap_profile.sh wenc`, перезагрузка,
   повторить; минус — энкодеры считают назад.
5. Колёса вывешены, Safety горит постоянно: `python3 tools/robot/bench_test.py`. Колёса должны
   крутиться вперёд и через 2 с остановиться. Потом `bench_test.py all`.
   Если runtime пишет `Discontinuous AP pose` — перезапустить runtime в окне `bringup`.
6. Пол: `ros2 topic hz /camera/image_raw` после запуска стека (~15 Гц), остановы по Safety,
   по закрытой камере и по препятствию.

## Если колёса не крутятся

21.12 в последнем стендовом тесте Rover каждый раз заново входил в Guided уже вооружённым, а
это возможно только при рабочей позиции EKF (Rover/mode.cpp, `Mode::enter`). Значит, газ
скорее всего считался, и смотреть надо дальше по цепочке: выходы MAIN, драйверы, питание.
Начинать с журнала 21.12 — до любых изменений параметров.

Нужно понять, даёт ли Pixhawk газ. Два способа:

- Журнал: Pixhawk пишет его, пока вооружён. Выключить робота, вынуть microSD из Pixhawk,
  через картридер скопировать последние `APM/LOGS/*.BIN`, вставить карту обратно;
  `python3 tools/robot/ap_log.py 000000NN.BIN`. В RCOU C1/C3 больше 1000 во время импульса —
  газ есть, дело в силовой части (питание драйверов HW-039, провода MAIN1–MAIN4, моторы).
  Всё время около 1000 — газ не даётся: смотреть THR (DesSpeed, Speed) и MSG.
- Кабель Micro-USB (с данными) Pixhawk -> USB Orange Pi: `python3 tools/robot/mavlink_usb.py
  outputs 10` во время `bench_test.py`, или `mavlink_usb.py motortest pct 30` (Safety горит,
  колёса вывешены) — тест мотора мимо EKF и ROS; `pct -30` — назад; если проценты отклонены
  («RC not calibrated»), `motortest pwm 1350` — прямой ШИМ мимо реле.

ШИМ есть (RCOU C1/C3 выше 1000), а колёса стоят — с преподавателем и мультиметром: 12 В на
силовых клеммах HW-039, 5 В логики и EN-входы, общая земля с Pixhawk, разъёмы MAIN1–MAIN4
сигнальным проводом к краю платы.

**Осторожно с задним ходом.** На мотор одно реле направления. Если на IBT-2 ШИМ подан на
RPWM, а реле — на LPWM, то назад заполнение получается 1−d: малая команда назад даст почти
полный ход. Задний ход и разворот на месте сначала только на подставке и малой командой.

## Заезд

`arm.sh` (Safety горит постоянно), в окне `control` Enter: стек ждёт зелёный светофор.
Прослойка `robocar_platform` сама включает Guided и управление после плановых остановок.
После заезда `arm.sh off`, Safety — чтобы мигала.
