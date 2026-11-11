#!/bin/bash
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

ros2 launch dummy_description display.launch.py rviz:=false > /tmp/display.launch.log 2>&1 &
LAUNCH_PID=$!
sleep 8

echo "=== topic list ==="
ros2 topic list | sort

echo "=== topic info /robot_description ==="
ros2 topic info /robot_description -v | head -20

echo "=== robot_description param ==="
ros2 param get /robot_state_publisher robot_description 2>&1 | head -c 200
echo

echo "=== tf (dynamic) one frame ==="
timeout 6 ros2 run tf2_ros tf2_echo base link6 2>&1 | head -12

echo "=== frames ==="
timeout 8 ros2 run tf2_ros tf2_monitor base link6 2>&1 | head -12

kill "$LAUNCH_PID" 2>/dev/null
sleep 2
pkill -f robot_state_publisher 2>/dev/null
pkill -f joint_state_publisher 2>/dev/null
pkill -f tf2_echo 2>/dev/null
pkill -f tf2_monitor 2>/dev/null
echo DONE
