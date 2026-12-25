# Hospital Demo — Autonomous Medical Supply Cart

Project xe đẩy vật tư y tế tự hành trong bệnh viện (`aws-robomaker-hospital-world`) dùng **ROS 2 Humble + Gazebo Classic + Nav2 + Risk-Aware A\* (`R(n)`)**.

## 1. Build
```bash
cd ~/ros2_ws
colcon build --packages-select aws_robomaker_hospital_world medical_cart_description risk_astar_planner
source install/setup.bash
```

## 2. Chạy hệ thống chính (bệnh viện có 4 người đi lại + Risk-Aware A\*)
Mở 3 terminal trong box `ros2_autocar`:

```bash
# Terminal 1: Gazebo + 4 người đi bộ + xe đẩy 4 bánh (LiDAR 2D 240° & 3D 16 lớp)
source ~/ros2_ws/install/setup.bash && ros2 launch ~/ros2_ws/hospital_demo/hospital_dynamic.launch.py
```
```bash
# Terminal 2: Nav2 + plugin Risk-Aware A* (R(n)) trên hospital_map_exact.yaml
source ~/ros2_ws/install/setup.bash && ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true map:=$HOME/ros2_ws/hospital_demo/map/hospital_map_exact.yaml params_file:=$HOME/ros2_ws/hospital_demo/hospital_cart_nav2_risk.yaml
```
```bash
# Terminal 3: RViz chọn điểm đến (có thể Add Map topic /risk_map để xem bản đồ nhiệt rủi ro)
source ~/ros2_ws/install/setup.bash && ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true
```

## 3. Tái tạo map nếu chỉnh sửa `hospital.world`
```bash
python3 ~/ros2_ws/hospital_demo/build_exact_map.py
```
