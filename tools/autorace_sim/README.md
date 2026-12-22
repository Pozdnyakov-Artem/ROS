# Проверка проезда в симуляторе AutoRace 2026

Мировая поза робота берётся из Gazebo (`/world/autorace_2026/dynamic_pose/info`, около 60 Гц,
через gz-transport, без ROS), геометрия лент — из мешей трассы (`surface-02` белая,
`surface-03` жёлтая). Одометрия не используется.

## Что считается выездом

Разрешённая область — полоса вместе с обеими лентами. Пунктир у парковки достроен до сплошной
ленты, стрелки, стоп-линия и клетки старта границами не считаются. Для каждого колеса
(два ведущих с пятном контакта 22 мм и задняя опора) считается расстояние до внешнего края
ленты:

- `запас` (по регламенту) — у самой внутренней точки пятна контакта. Меньше нуля — пятно
  целиком за внешним краем ленты, это **выезд**.
- `строгий` — у самой внешней точки. Меньше нуля — колесо частично вышло за край (**заступ**,
  по регламенту ещё не выезд).

Точность растра 1 мм.

## Команды (в контейнере, после `source /ws/env.sh`)

```bash
# записать проезд (120 с по часам симуляции) и получить отчёт
python3 tools/autorace_sim/lane_monitor.py --out /ws/trials/run1 --duration 120

# до конца круга (второе пересечение линии старта), но не дольше 300 с
python3 tools/autorace_sim/lane_monitor.py --out /ws/trials/lap1 --duration 300 --laps 1

# разобрать готовую траекторию ещё раз
python3 tools/autorace_sim/lane_monitor.py --csv /ws/trials/run1/traj.csv

# текущая мировая поза (ведущая ось): один раз или каждые 0.5 с
python3 tools/autorace_sim/gt_pose.py
python3 tools/autorace_sim/gt_pose.py --watch 0.5

# тесты (симулятор не нужен)
python3 -m pytest tools/autorace_sim
```

Запись останавливается по `--duration`, `--laps`, `--stop-on-exit` или по SIGINT/SIGTERM.
Код возврата 1, если был выезд. Для станции парковки добавьте `--allow-parking`: клетки и
въезд в них считаются разрешённой областью.

В каталоге `--out`:

- `report.txt` — итог, таблица по участкам (время, путь, средняя скорость, минимальные запасы,
  число выездов и заступов), список событий с временем симуляции и местом;
- `report.json` — то же для скриптов;
- `traj.csv` — `t, x, y, z, roll, pitch, yaw, margin, margin_strict, section` на каждый отсчёт;
- `map.png` — траектория на схеме трассы, выезды красным, заступы жёлтым.

Участки заданы прямоугольниками в `track.py` (`SECTIONS`): `start_straight`, `turn_1`, `bumps`,
`turn_2`, `zigzag`, `construction`, `turn_3`, `left_straight`, `turn_4`, `parking_straight`,
`hairpin_1`, `gate_straight`, `hairpin_2`.

## Возмущённые старты

`perturb.py` проверяет, как регулятор полосы возвращается в полосу после сдвига и разворота
(так робот может оказаться после станции). В 18 точках круга робот ставится на половину
штатного запаса ближе к краю и на 0.35 рад «наружу», в обе стороны по очереди, и едет 6 с.
Нужны: чистый круг, записанный `lane_monitor.py` от линии старта (`traj.csv`), запущенный
стек с `start_state: CRUISE`, убранные блоки стройки и открытый шлагбаум.

```bash
python3 tools/autorace_sim/perturb.py /ws/trials/lap1/traj.csv --out /ws/trials/perturb.csv
```

## В своём скрипте

```python
import sys
sys.path.insert(0, '/ws/tools/autorace_sim')
from gt_pose import GroundTruth
import lanecheck
import track

source = GroundTruth()                      # или GroundTruth(callback)
t, x, y, z, roll, pitch, yaw = source.wait()
course = track.load_track()
rule, strict = lanecheck.wheel_margins(course, x, y, yaw)   # по колёсам: left, right, rear
source.close()
```

Телепорт робота (`reset.sh`) рвёт траекторию: путь через разрыв не считается.

## Помехи как на настоящей трассе

Узел помех живёт в пакете `src/robocar_sim_tools` (описание профилей — в его README):
`ros2 launch robocar_bringup robocar_lane.launch.py disturb:=real` или
`LAUNCH_ARGS="disturb:=real" /ws/lap_run.sh NAME`. Судья и `lane_monitor.py` берут позу из
Gazebo, помехи на них не влияют.

`disturb_check.py` сравнивает исходные топики и `/disturbed/...` при запущенном узле: метки
времени, частоты, задержку публикации.

```bash
python3 tools/autorace_sim/disturb_check.py --seconds 12
```

## Детекторы станций по каждому кадру круга

`frame_rec.py` пишет кадры камеры (PNG) с мировой позой из Gazebo, одометрией и состоянием
стейт-машины; `station_scan.py` прогоняет по записи детекторы шлагбаума (стоп-линия, опущенная
и поднятая стрела) и начало станций GATE и PARKING и печатает, на каких участках трассы они
срабатывают, и ошибку дальности до стоп-линии против Gazebo.

```bash
# круг с записью искажённых кадров (узел помех запущен, стек едет как обычно)
python3 tools/autorace_sim/frame_rec.py --out /ws/frames/lap1 --seconds 200 \
  --image /disturbed/camera/image_raw --odom /disturbed/odom &
LAUNCH_ARGS="disturb:=real" /ws/lap_run.sh lap1 --first left --occupied right

python3 tools/autorace_sim/station_scan.py /ws/frames/lap1 \
  --config src/robocar_bringup/config/robocar.yaml
```

Станция после начала заводится заново, поэтому одно место трассы даёт несколько начал подряд.
Опущенную стрелу видно и с поворота перед прямой парковки, и из шпильки перед шлагбаумом — это
настоящая стрела; от начала GATE там защищают `station_min_path` и `station_gap`.

## Привод с разгоном как у runtime r6

`platform:=fake runtime_limits:=robot` — пределы, поднятые на нашем роботе (0.25 м/с и 0.7 рад/с);
с `calib:=robot_drive.yaml,race.yaml` — ещё и запаздывание поворота и скорости настоящего заезда.
22.12 так пройдено 50 из 50 за 177–184 с.

`platform:=fake runtime_limits:=r6accel` — прослойка и имитация runtime со скоростями
симулятора (0.40 м/с, 1.25 рад/с), но с разгоном r6 (0.25 м/с², 0.75 рад/с², шаг 0.1 с). Так
проверяются станции, которым мешает инерция привода (стройка):

```bash
LAUNCH_ARGS="platform:=fake runtime_limits:=r6accel" /ws/lap_run.sh r6a_1 --first left --occupied right
# то же с шумом лидара: свой профиль помех с scan_sigma
LAUNCH_ARGS="platform:=fake runtime_limits:=r6accel disturb:=/ws/prof/lidar3.yaml" /ws/lap_run.sh r6a_2
```
