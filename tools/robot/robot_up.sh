#!/bin/bash
# Agent, лидар и runtime в окнах tmux «robot» (по руководству robocar)
tmux kill-session -t robot 2>/dev/null
tmux new-session -d -s robot -n agent
tmux send-keys -t robot:agent "source ~/.bashrc; ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyS3 -b 115200 -v 4" Enter
tmux new-window -t robot -n lidar
tmux send-keys -t robot:lidar "source ~/.bashrc; ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/ttyS0 serial_baudrate:=460800 frame_id:=laser_frame scan_mode:=Standard inverted:=false angle_compensate:=true" Enter
sleep 8
tmux new-window -t robot -n bringup
tmux send-keys -t robot:bringup "source ~/.bashrc; ros2 launch robocar_runtime bringup.launch.py ap_estimator_verified:=true" Enter
tmux new-window -t robot -n control
# команда стека набрана, но не запущена: Enter — когда робот вооружён и стоит на старте
tmux send-keys -t robot:control "source ~/.bashrc; ros2 launch robocar_bringup robocar_lane.launch.py platform:=robot"
echo "tmux robot: agent, lidar, bringup, control (ssh -t robocar tmux attach -t robot)"
