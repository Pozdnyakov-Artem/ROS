#!/bin/bash
# Поставить текущий код с ноутбука на робота и собрать (запускать на ноутбуке, робот включён).
# На роботе ~/team_ws/src/team — копия репозитория; обновляются только пакеты стека и tools/robot.
HOST=${HOST:-robocar}
cd "$(dirname "$0")/../.." || exit 1
PKGS="lane_controller robocar_mission robocar_safety robocar_platform robocar_bringup"
if ssh "$HOST" 'pgrep -f "[l]ib/robocar_platform/platform" >/dev/null'; then
    echo 'на роботе запущен стек — сначала остановить заезд'; exit 1
fi
for p in $PKGS; do
    rsync -a --delete --exclude __pycache__ --exclude .pytest_cache "src/$p" "$HOST:team_ws/src/team/src/" || exit 1
done
rsync -a --exclude __pycache__ tools/robot/ "$HOST:team_ws/src/team/tools/robot/" || exit 1
ssh "$HOST" "source /opt/ros/lyrical/setup.bash; source ~/ardu_ws/install/setup.bash; cd ~/team_ws && \
    colcon build --packages-select $PKGS 2>&1 | tail -3" || exit 1
# собранный код и исходники должны совпасть
for f in lane_controller/lane_controller/guard.py robocar_mission/robocar_mission/mission.py \
        robocar_mission/robocar_mission/construction.py robocar_mission/robocar_mission/parking.py \
        robocar_platform/robocar_platform/lens.py; do
    n=$(basename "$f")
    a=$(md5 -q "src/$f" 2>/dev/null || md5sum "src/$f" | cut -d' ' -f1)
    ssh "$HOST" "md5sum \$(find -L ~/team_ws/install/${f%%/*} -name $n | head -1)" | grep -q "$a" \
        && echo "$n: на роботе новая версия" || { echo "$n: НА РОБОТЕ СТАРАЯ ВЕРСИЯ"; exit 1; }
done
git log -1 --format='поставлен код: %h %s'
[ -z "$(git status --porcelain src tools/robot)" ] || echo '(есть незакоммиченные правки)'
