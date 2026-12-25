# Hospital Demo — Autonomous Medical Supply Cart

## 1. Clone map bệnh viện (`aws-robomaker-hospital-world`)
```bash
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/aws-robotics/aws-robomaker-hospital-world.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select aws_robomaker_hospital_world medical_cart_description
source install/setup.bash
```

*(Nếu chỉ muốn build và test nhanh robot xe đẩy trên `office.world` có sẵn:)*
```bash
cd ~/ros2_ws
colcon build --packages-select medical_cart_description
source install/setup.bash
ros2 launch medical_cart_description cart_in_office.launch.py
```

## 2. Chạy robot xe đẩy trong map bệnh viện
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch medical_cart_description hospital_cart.launch.py
```

## 3. Quét & lưu bản đồ 2D (SLAM)
Mở 2 terminal mới:
```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Sau khi lái xe quét xong bệnh viện:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/hospital_demo/map/hospital_map
```

## 4. Chạy Nav2 với xe đẩy y tế
```bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=true \
  map:=$HOME/ros2_ws/hospital_demo/map/hospital_map.yaml \
  params_file:=$HOME/ros2_ws/hospital_demo/hospital_cart_nav2.yaml
```

## 5. Chạy kịch bản giao vật tư tự động
Chỉnh danh sách `GOALS` trong `run_hospital_goals.py` theo tọa độ thực đo trên RViz, sau đó:
```bash
python3 ~/ros2_ws/hospital_demo/run_hospital_goals.py --laps 1 --tag hospital_test
```

