# Hospital Demo — Autonomous Medical Supply Cart

Bản đồ chuẩn 100% bệnh viện đã được dựng sẵn trực tiếp từ 3D collision mesh (`hospital_map_exact.yaml`) bằng [build_exact_map.py](build_exact_map.py).

## 1. Build robot
```bash
cd ~/ros2_ws
colcon build --packages-select aws_robomaker_hospital_world medical_cart_description
source install/setup.bash
```

## 2. Chạy Gazebo + Nav2 (A*) + RViz
Mở 3 terminal trong box `ros2_autocar`:

```bash
# Terminal 1: Gazebo + xe đẩy 4 bánh + LiDAR 2D (240°) & 3D (16 lớp)
source ~/ros2_ws/install/setup.bash && ros2 launch medical_cart_description hospital_cart.launch.py
```
```bash
# Terminal 2: Nav2 + A* chuẩn với hospital_map_exact.yaml
source ~/ros2_ws/install/setup.bash && ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true map:=$HOME/ros2_ws/hospital_demo/map/hospital_map_exact.yaml params_file:=$HOME/ros2_ws/hospital_demo/hospital_cart_nav2.yaml
```
```bash
# Terminal 3: RViz để chọn điểm đến (Nav2 Goal)
source ~/ros2_ws/install/setup.bash && ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true
```

## 3. Chạy kịch bản giao vật tư tự động & xuất CSV
Chỉnh tọa độ `GOALS` trong `run_hospital_goals.py`, sau đó:
```bash
python3 ~/ros2_ws/hospital_demo/run_hospital_goals.py --laps 1 --tag astar_standard
```

## 4. Tái tạo map nếu thay đổi `hospital.world`
```bash
python3 ~/ros2_ws/hospital_demo/build_exact_map.py
```
