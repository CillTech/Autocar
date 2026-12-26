#!/usr/bin/env bash
# Cleanly stop ALL Gazebo, Nav2, RViz, walker, and ROS 2 orphan processes.
# Usage:
#   killros   (alias for: bash ~/ros2_ws/hospital_demo/killall_hospital.sh)

echo "[killros] Stopping all Gazebo & ROS 2 processes..."
killall -9 gzserver gzclient rviz2 2>/dev/null || true
pkill -9 -f "[/]gzserver" 2>/dev/null || true
pkill -9 -f "[/]gzclient" 2>/dev/null || true
pkill -9 -f "[/]rviz2" 2>/dev/null || true
pkill -9 -f "[p]ointcloud_to_laserscan_node" 2>/dev/null || true
pkill -9 -f "[r]obot_state_publisher" 2>/dev/null || true
pkill -9 -f "[w]alker_patrol.py" 2>/dev/null || true
pkill -9 -f "[c]omponent_container_isolated" 2>/dev/null || true
pkill -9 -f "[a]sync_slam_toolbox_node" 2>/dev/null || true
pkill -9 -f "[e]xplore_lite" 2>/dev/null || true
pkill -9 -f "[r]os2 launch" 2>/dev/null || true

if [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
fi
ros2 daemon stop >/dev/null 2>&1 || true
ros2 daemon start >/dev/null 2>&1 || true

echo "[killros] Remaining gzserver processes:"
pgrep -af "[/]gzserver" || echo "  (none - clean!)"
echo "[killros] Remaining ROS 2 nodes:"
ros2 node list 2>/dev/null || true
