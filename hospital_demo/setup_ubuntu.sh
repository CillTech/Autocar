#!/usr/bin/env bash
# One-command installer & builder for Ubuntu 22.04 LTS (native or VirtualBox on Windows).
#
# Usage:
#   bash ~/ros2_ws/hospital_demo/setup_ubuntu.sh
set -eo pipefail

WS_DIR="${HOME}/ros2_ws"
SRC_DIR="${WS_DIR}/src"

echo "=== [1/4] Installing required ROS 2 Humble & Gazebo packages ==="
sudo apt update
sudo apt install -y \
  git \
  python3-pip \
  python3-pil \
  python3-yaml \
  python3-colcon-common-extensions \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard

echo "=== [2/4] Ensuring ROS 2 Humble & aliases are in ~/.bashrc ==="
if ! grep -q "/opt/ros/humble/setup.bash" "${HOME}/.bashrc" 2>/dev/null; then
  echo "source /opt/ros/humble/setup.bash" >> "${HOME}/.bashrc"
fi
if ! grep -q "runros1=" "${HOME}/.bashrc" 2>/dev/null; then
  cat >> "${HOME}/.bashrc" <<'EOF'
alias killros='bash ~/ros2_ws/hospital_demo/killall_hospital.sh'
alias runros1='source ~/ros2_ws/install/setup.bash && ros2 launch ~/ros2_ws/hospital_demo/hospital_dynamic.launch.py'
alias runros2='source ~/ros2_ws/install/setup.bash && ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true map:=$HOME/ros2_ws/hospital_demo/map/hospital_map_exact.yaml params_file:=$HOME/ros2_ws/hospital_demo/hospital_cart_nav2_risk.yaml'
alias runros3='source ~/ros2_ws/install/setup.bash && ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true'
EOF
fi

echo "=== [3/4] Checking aws-robomaker-hospital-world ==="
mkdir -p "${SRC_DIR}"
if [[ ! -f "${SRC_DIR}/aws-robomaker-hospital-world/package.xml" ]]; then
  echo "Cloning aws-robomaker-hospital-world (branch: ros2)..."
  rm -rf "${SRC_DIR}/aws-robomaker-hospital-world"
  git clone -b ros2 https://github.com/aws-robotics/aws-robomaker-hospital-world.git \
    "${SRC_DIR}/aws-robomaker-hospital-world"
fi

echo "=== [4/4] Building ROS 2 packages ==="
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
cd "${WS_DIR}"
colcon build --packages-select \
  aws_robomaker_hospital_world \
  medical_cart_description \
  risk_astar_planner

# Add VirtualBox note if running inside a VM
VIRT="$(systemd-detect-virt 2>/dev/null || true)"
echo ""
echo "================================================================"
echo " Setup complete!"
echo " Run in 3 terminals using aliases:"
echo "   killros   (clean up old processes)"
echo "   runros1   (Gazebo + 4 pedestrians + medical cart)"
echo "   runros2   (Nav2 + Risk-Aware A* R(n))"
echo "   runros3   (RViz2)"
if [[ "${VIRT}" == "oracle" ]]; then
  echo " (Detected VirtualBox VM — run 'export LIBGL_ALWAYS_SOFTWARE=1' if Gazebo is black)"
fi
echo "================================================================"

