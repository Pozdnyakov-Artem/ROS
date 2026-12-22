#!/bin/bash
# Не пускать ROS-трафик своего домена в сеть: у всех robocar по руководству домен 23, и на общей
# Wi-Fi команды Arm/Guided/cmd_vel приходят чужим роботам, а их команды — нам. До перезагрузки.
# isolate.sh — закрыть, isolate.sh off — открыть (например, для RViz на ноутбуке).
D=${ROS_DOMAIN_ID:-23}
P=$((7400 + 250 * D)):$((7649 + 250 * D))
for i in wlan0 p2p0 wt0; do
    for r in "INPUT -i" "OUTPUT -o"; do
        while sudo iptables -D $r $i -p udp --dport $P -j DROP 2>/dev/null; do :; done
        [ "$1" = off ] || sudo iptables -A $r $i -p udp --dport $P -j DROP
    done
done
echo "домен $D, порты $P: правил $(sudo iptables -S | grep -c "$P")"
