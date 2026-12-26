# Xe Đẩy Vật Tư Y Tế Tự Hành Trong Bệnh Viện (Autonomous Medical Supply Cart)

Dự án mô phỏng robot tự hành vận chuyển vật tư y tế trong môi trường bệnh viện (`aws-robomaker-hospital-world`) trên nền **ROS 2 Humble**, **Gazebo Classic** và **Nav2**, tích hợp thuật toán tìm đường nâng cấp **Risk-Aware A\* (`R(n)`)**.

> Hướng dẫn cài đặt chi tiết cho Ubuntu / Windows (VirtualBox & WSL2): xem [SETUP_GUIDE.md](SETUP_GUIDE.md).

---

## 1. Mục tiêu đề tài
- Xây dựng mô hình **robot xe đẩy vật tư y tế 4 bánh tự hành** hoạt động ổn định trong không gian bệnh viện có hành lang và cửa phòng hẹp.
- Xây dựng **bản đồ 2D độ chính xác cao** bao quát cả vật cản tầm thấp lẫn tầm lửng/cao (tới chiều cao xe đẩy).
- Tích hợp **tác nhân động (người đi bộ qua lại)** trong sảnh và hành lang chính để mô phỏng môi trường bệnh viện thực tế.
- Cải tiến thuật toán lập đường đi toàn cục **A\*** bằng **hàm đánh giá rủi ro $R(n)$** nhằm ưu tiên an toàn, tránh sát tường/giường bệnh, tránh khu vực đông người và giảm cua gắt.

---

## 2. Kiến trúc hệ thống

| Thành phần | Công nghệ / File | Mô tả |
|---|---|---|
| **Môi trường bệnh viện động** | [hospital_dynamic.world](hospital_dynamic.world), [hospital_dynamic.launch.py](hospital_dynamic.launch.py), [walker_patrol.py](walker_patrol.py) | Mở rộng từ `aws-robomaker-hospital-world` với 4 người đi tuần qua lại tại sảnh chính và các hành lang (sử dụng `libgazebo_ros_planar_move.so`). |
| **Mô hình robot** | [medical_cart.urdf.xacro](../src/medical_cart_description/urdf/medical_cart.urdf.xacro) | Xe đẩy 4 bánh chủ động nhỏ gọn (`0.60 × 0.48 m`), 2 tầng kệ đựng vật tư, thùng y tế dấu chữ thập đỏ, `odometry_source: WORLD`. |
| **Hệ thống cảm biến kép** | LiDAR 2D (`/scan`) & LiDAR 3D (`/points` → `/scan_3d`) | LiDAR 2D (`240°`, cao `0.32 m`) phục vụ định vị AMCL ổn định; LiDAR 3D (`360° × 16` lớp, cao `1.125 m`, lọc `0.35–1.25 m`) qua `pointcloud_to_laserscan` giúp phát hiện vật cản lửng/cao trong Nav2 costmap. |
| **Bản đồ bệnh viện** | [build_exact_map.py](build_exact_map.py), [hospital_map_exact.yaml](map/hospital_map_exact.yaml) | Dựng trực tiếp từ **148 mô hình 3D collision mesh** ở 5 lớp độ cao (`0.18–1.15 m`), đạt độ phủ 100% (`563 × 1201 px @ 0.05 m/px`), đồng bộ tọa độ 1:1 với Gazebo. |
| **Lập đường đi (Global Planner)** | [src/risk_astar_planner](../src/risk_astar_planner) | Custom plugin C++ kế thừa `nav2_core::GlobalPlanner`, triển khai **Risk-Aware A\*** và xuất bản đồ nhiệt `/risk_map`. |
| **Điều khiển bám đường (Local Planner)** | [hospital_cart_nav2_risk.yaml](hospital_cart_nav2_risk.yaml) | Nav2 `DWBLocalPlanner` (`min_vel_x: 0.0` giữ mũi LiDAR đi trước, hỗ trợ `BackUp` recovery) kết hợp `AMCL`. |

![Bản đồ bệnh viện đầy đủ](map/hospital_map_exact_preview.png)

---

## 3. Thuật toán nâng cấp: Risk-Aware A\* (`R(n)`)

Plugin [risk_astar_planner.cpp](../src/risk_astar_planner/src/risk_astar_planner.cpp) mở rộng hàm chi phí $g(n)$ của A\* chuẩn (8 hướng, heuristic khoảng cách Octile) bằng hàm đánh giá rủi ro tổng hợp $R(n) \in [0, 1]$:

$$f(n) = g(n) + h(n)$$

$$g(n) = g(\text{parent}) + d(\text{parent}, n) \cdot \big(1 + \alpha \cdot R(n)\big)$$

$$R(n) = \text{clamp}\big(w_{\text{obs}} \cdot R_{\text{obs}}(n) + w_{\text{zone}} \cdot R_{\text{zone}}(n) + w_{\text{turn}} \cdot R_{\text{turn}}(n),\ 0,\ 1\big)$$

Trong đó:
- **$R_{\text{obs}}(n) = (\text{costmap}[n] / 252)^p$:** phạt các ô nằm sát tường, giường bệnh, góc khuất.
- **$R_{\text{zone}}(n) = \max_k a_k \exp\!\left(-\frac{(x-x_k)^2+(y-y_k)^2}{2\sigma_k^2}\right)$:** vùng rủi ro Gaussian tại các khu vực đông người / làn đi bộ (`risk_zones`).
- **$R_{\text{turn}}(n)$:** phạt đổi hướng liên tục để xe đẩy vật tư di chuyển mượt, tránh rung lắc.
- **$\alpha$ (`risk_weight`):** hệ số điều chỉnh mức độ ưu tiên an toàn (khi $\alpha = 0$ thuật toán trở về A\* chuẩn).

Ngoài đường đi, plugin còn xuất trực tiếp bản đồ nhiệt **`/risk_map`** (`nav_msgs/OccupancyGrid`) để quan sát trực quan phân bố rủi ro trên RViz2.

---

## 4. Cấu trúc thư mục chính

```text
ros2_ws/
├── hospital_demo/
│   ├── README.md                      # Tài liệu trình bày dự án (file này)
│   ├── SETUP_GUIDE.md                 # Hướng dẫn cài đặt Ubuntu / Windows
│   ├── build_exact_map.py             # Tạo bản đồ 2D từ 3D collision mesh
│   ├── hospital_dynamic.world         # Thế giới bệnh viện + 4 người đi bộ
│   ├── hospital_dynamic.launch.py     # Launch Gazebo + 4 người + xe đẩy
│   ├── walker_patrol.py               # Node điều khiển người đi tuần
│   ├── hospital_cart_nav2_risk.yaml   # Cấu hình Nav2 + Risk-Aware A* (chính)
│   ├── killall_hospital.sh            # Script dọn tiến trình ROS 2 / Gazebo
│   ├── setup_ubuntu.sh                # Script cài đặt & build tự động
│   └── map/
│       ├── hospital_map_exact.pgm
│       ├── hospital_map_exact.yaml
│       └── hospital_map_exact_preview.png
└── src/
    ├── aws-robomaker-hospital-world/  # Tài nguyên mô hình bệnh viện 3D
    ├── medical_cart_description/      # URDF/Xacro & launch xe đẩy 4 bánh
    └── risk_astar_planner/            # Custom Nav2 C++ plugin Risk-Aware A*
```
