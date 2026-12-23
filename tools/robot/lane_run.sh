#!/bin/bash
# Езда по полосе без светофора и станций, с записью bag и ограничением по времени.
#   lane_run.sh look        — только посмотреть: стек работает, робот не вооружён, кадры в /tmp
#   lane_run.sh 20          — ехать 20 с, затем Hold и Disarm
#   MODE=race lane_run.sh 270 — полный заезд: светофор, торможение и все станции
#   MODE=race,from_parking lane_run.sh 60 — то же с середины трассы (from_construction, from_gate)
# Человек идёт рядом, Safety под рукой. Перед камерой и лидаром свободно.
cd "$(dirname "$0")" || exit 1
set -m  # фоновые процессы — в своих группах, иначе не слышат SIGINT
source /opt/ros/lyrical/setup.bash
source ~/ardu_ws/install/setup.bash
source ~/team_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-23}
./isolate.sh
if [ "$(timeout 8 ros2 topic info /ap/time 2>/dev/null | awk '/Publisher/{print $3}')" != 1 ]; then
    echo '/ap/time: издатель не один (нет Agent или в домене чужой робот) — не еду'; exit 1
fi
SEC=$1
# MODE — имена файлов рядом через запятую, поздний важнее
CALIB=$PWD/track.yaml
for m in $(echo "${MODE:-lane_only}" | tr ',' ' '); do
    [ -f "$m.yaml" ] || { echo "нет файла $m.yaml"; exit 1; }
    CALIB=$CALIB,$PWD/$m.yaml
done
stop() {
    # сначала стек: без команд runtime сам уходит в Hold за 0.3 с
    [ -n "$STACK" ] && kill -INT -- -$STACK 2>/dev/null
    sleep 1
    [ "$SEC" = look ] || ./arm.sh off | tail -1
    [ -n "$BAG" ] && kill -INT -- -$BAG 2>/dev/null
    [ -n "$TIMER" ] && kill $TIMER 2>/dev/null
    wait 2>/dev/null
}
trap stop EXIT
trap 'exit 1' INT TERM
# и стеку, и записи: кадры камеры не помещаются в общую память Fast DDS по умолчанию
export FASTDDS_DEFAULT_PROFILES_FILE=$PWD/fastdds.xml
if [ "$SEC" != look ]; then
    case "$SEC" in ''|*[!0-9]*) echo "использование: $0 look | секунды"; exit 1 ;; esac
    timeout 8 ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: true}' | tail -1
    tmux kill-window -t robot:bringup 2>/dev/null
    tmux new-window -t robot -n bringup
    tmux send-keys -t robot:bringup "source ~/.bashrc; ros2 launch robocar_runtime bringup.launch.py ap_estimator_verified:=true" Enter
    sleep 5
    mkdir -p ~/bags
    OUT=~/bags/lane_$(date +%m%d_%H%M%S)
    ros2 bag record -o "$OUT" --topics /camera/image_raw /scan /odom /cmd_vel /lane/cmd_vel /ap/status \
        /ap/imu/experimental/data /mission/state /platform/status /safety/stop_reason \
        /lane_controller/telemetry >/tmp/bag.log 2>&1 &
    BAG=$!
    sleep 2
    kill -0 $BAG 2>/dev/null || { echo "запись bag не началась:"; tail -2 /tmp/bag.log; exit 1; }
fi
# журнал — не в /tmp: он пропадает, если выключить питание
mkdir -p ~/logs
LOG=~/logs/stack_$(date +%m%d_%H%M%S).log
ln -sf "$LOG" /tmp/stack.log
ros2 launch robocar_bringup robocar_lane.launch.py platform:=robot calib:="$CALIB" >"$LOG" 2>&1 &
STACK=$!
if [ "$SEC" = look ]; then
    sleep 5; python3 grab.py; exit 0
fi
# не просто sleep: пока он идёт, bash не выполняет trap, и Ctrl+C не останавливал заезд
sleep $((SEC + 5)) &
TIMER=$!
wait $TIMER
echo "записано: $OUT"
