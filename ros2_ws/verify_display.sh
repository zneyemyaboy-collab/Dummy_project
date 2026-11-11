#!/bin/bash
set -u
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

ros2 launch dummy_description display.launch.py rviz:=false > /tmp/display.launch.log 2>&1 &
LAUNCH_PID=$!
sleep 8

echo "=== topic list ==="
ros2 topic list

echo "=== joint_states ==="
timeout 6 ros2 topic echo /joint_states --once

echo "=== tf_static ==="
timeout 6 ros2 topic echo /tf_static --once | head -40

echo "=== robot_description (first 300 chars) ==="
timeout 6 ros2 topic echo /robot_description --once --qos-durability transient_local | head -c 300
echo

kill "$LAUNCH_PID" 2>/dev/null
sleep 2
pkill -f robot_state_publisher 2>/dev/null
pkill -f joint_state_publisher 2>/dev/null

echo "=== launch log ==="
tail -25 /tmp/display.launch.log
