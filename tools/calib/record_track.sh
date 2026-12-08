#!/bin/bash
# Запись камеры робота для калибровки цветов: один bag на одно место трассы.
#   tools/calib/record_track.sh МЕСТО [СЕКУНД]
#   tools/calib/record_track.sh start_light 40
# Переменные: CAMERA (топик камеры, по умолчанию /camera/image_raw), OUT (папка, ~/calib_bags).
# Пишется: камера, camera_info, /odom, /imu, /scan, /tf (что из этого есть), формат sqlite3 —
# его читает tools/calib/frames.py без ROS.
set -u
place=${1:?укажите место: start_light, lane, finish, brake, parking, island, gate, glare, ...}
sec=${2:-15}
camera=${CAMERA:-/camera/image_raw}
out=${OUT:-$HOME/calib_bags}
mkdir -p "$out"
name="$out/$(date +%H%M%S)_$place"

topics=$(ros2 topic list 2>/dev/null)
if ! grep -qx "$camera" <<< "$topics"; then
  echo "нет топика $camera; топики с кадрами (задайте CAMERA=...):"
  ros2 topic list -t | grep -E "sensor_msgs/msg/(Compressed)?Image" || echo "  нет ни одного"
  exit 1
fi
record="$camera"
for t in "${camera%/*}/camera_info" /odom /imu /scan /tf /tf_static; do
  if grep -qx "$t" <<< "$topics"; then record="$record $t"; fi
done
storage="-s sqlite3"
if ! ros2 bag list storage 2>/dev/null | grep -q sqlite3; then
  storage=""
  echo "плагина sqlite3 нет: пишу формат по умолчанию (mcap), читать frames.py через rosbag2_py"
fi
# с Iron топики передаются через --topics (в Humble — просто списком)
if ros2 bag record -h 2>/dev/null | grep -q -- "--topics"; then
  topics_arg="--topics $record"
else
  topics_arg="$record"
fi
echo "запись $sec с в $name: $record"
# ros2 bag record завершает файл по SIGINT; +3 с на поиск топиков; если SIGINT не сработал
# (скрипт запущен в фоне из другого скрипта — там SIGINT игнорируется), через 10 с KILL:
# metadata.yaml тогда не будет, но кадры из .db3 frames.py прочитает
timeout -s INT -k 10 $((sec + 3)) ros2 bag record $storage -o "$name" $topics_arg \
  > "$name.log" 2>&1
if [ ! -f "$name/metadata.yaml" ]; then
  echo "запись остановлена принудительно (нет metadata.yaml); кадры: tools/calib/frames.py $name"
  exit 0
fi
ros2 bag info "$name" 2>/dev/null | grep -E "Duration|Count|$camera" | sed 's/^/  /'
if ! ros2 bag info "$name" 2>/dev/null | grep "$camera" | grep -qv "Count: 0"; then
  echo "кадров нет: смотрите $name.log"
  exit 1
fi
