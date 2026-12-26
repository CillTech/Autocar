# Hướng dẫn cài đặt & chạy (Ubuntu Linux & Windows)

Tài liệu này dành cho thành viên nhóm khi cài đặt và chạy mô phỏng trên máy **Ubuntu 22.04 LTS** hoặc **Windows (VirtualBox / WSL2)**.

---

## 1. Ubuntu 22.04 LTS (máy thật)

### Cài đặt (chỉ làm 1 lần)
```bash
git clone https://github.com/CillTech/Autocar.git ~/ros2_ws
bash ~/ros2_ws/hospital_demo/setup_ubuntu.sh
source ~/.bashrc
```
Script `setup_ubuntu.sh` sẽ tự động:
- Cài đủ ROS 2 Humble, Gazebo Classic, Nav2, `pointcloud_to_laserscan`, `xacro`, `colcon`.
- Thêm `source /opt/ros/humble/setup.bash` vào `~/.bashrc`.
- Clone `aws-robomaker-hospital-world` (nhánh `ros2`) nếu thiếu.
- Build cả 3 package: `aws_robomaker_hospital_world`, `medical_cart_description`, `risk_astar_planner`.
- Tự động thêm 4 alias: `killros`, `runros1`, `runros2`, `runros3`.

### Chạy mô phỏng
Mở 3 terminal riêng biệt:
```bash
# Trước khi chạy (hoặc khi cần reset sạch tiến trình cũ)
killros
```
1. **Terminal 1 — Gazebo + 4 người đi lại + xe đẩy 4 bánh:**
   ```bash
   runros1
   ```
   *(Đợi hiện đủ bản đồ bệnh viện và xe đẩy đứng ở sảnh trước thang máy.)*
2. **Terminal 2 — Nav2 + Risk-Aware A\* `R(n)` + `DWBLocalPlanner`:**
   ```bash
   runros2
   ```
   *(Đợi tới khi log hiện `Creating bond timer...`.)*
3. **Terminal 3 — RViz2:**
   ```bash
   runros3
   ```
   *(Đợi hiện `Navigation: active` và `Localization: active`, sau đó bấm **`Nav2 Goal`** chọn điểm đến màu trắng trên bản đồ. Có thể thêm `Map` với topic `/risk_map` để xem bản đồ nhiệt rủi ro.)*

---

## 2. Windows — VirtualBox (Ubuntu 22.04 LTS)

### Cấu hình máy ảo khuyến nghị
- **CPU:** tối thiểu **4 cores**
- **RAM:** **6 – 8 GB**
- **Ổ cứng:** **40 – 50 GB**
- **Hiển thị (Settings → Display):**
  - Graphics Controller: **`VMSVGA`**
  - Video Memory: **`128 MB`**
  - Tick **Enable 3D Acceleration**
- Cài **VirtualBox Guest Additions** bên trong Ubuntu để hỗ trợ đồ họa mượt hơn.

### Cài đặt & chạy trong Ubuntu (VirtualBox)
Làm giống hệt Mục 1:
```bash
git clone https://github.com/CillTech/Autocar.git ~/ros2_ws
bash ~/ros2_ws/hospital_demo/setup_ubuntu.sh
source ~/.bashrc
```
Chạy bằng `killros` → `runros1` → `runros2` → `runros3`.

> **Nếu Gazebo hoặc RViz bị màn hình đen / lỗi OpenGL trong VirtualBox:**
> Thêm dòng này vào `~/.bashrc` rồi mở lại terminal:
> ```bash
> echo "export LIBGL_ALWAYS_SOFTWARE=1" >> ~/.bashrc
> source ~/.bashrc
> ```

---

## 3. Windows — WSL2 (Ubuntu 22.04 LTS, mượt hơn VirtualBox)

1. Mở PowerShell (Administrator) trên Windows và cài Ubuntu 22.04:
   ```powershell
   wsl --install -d Ubuntu-22.04
   ```
2. Mở terminal **Ubuntu 22.04** và chạy đúng các lệnh ở Mục 1 (`git clone`, `setup_ubuntu.sh`, `killros`, `runros1`, `runros2`, `runros3`).

---

## 4. Dọn sạch tiến trình trước khi chạy (RẤT QUAN TRỌNG)

Để tránh lỗi 2 `gzserver` chạy trùng nhau (`Entity [medical_cart] already exists`, `Detected jump back in time`, xe đứng đơ):

| Nền tảng | Lệnh dọn sạch trước khi chạy |
|---|---|
| **Fedora / Linux dùng Distrobox** (container `ros2_autocar`) | Trên **terminal host** (ngoài box): `distrobox stop -y ros2_autocar` → sau đó mở lại tab `ros2_autocar`. |
| **Ubuntu 22.04 LTS (máy thật)** | Chạy `killros` (gọi `killall_hospital.sh`). |
| **Windows — VirtualBox (Ubuntu 22.04)** | Chạy `killros` trong Ubuntu (nếu treo cứng có thể restart máy ảo). |
| **Windows — WSL2 (Ubuntu 22.04)** | Chạy `killros` trong Ubuntu — nếu vẫn còn sót, mở PowerShell chạy `wsl --shutdown` rồi mở lại Ubuntu. |

> **Lưu ý kiểm tra (áp dụng cho mọi nền tảng):**
> Sau khi chạy lệnh dọn sạch, luôn kiểm tra lại bằng:
> ```bash
> ros2 node list
> ```
> **Nếu vẫn còn bất kỳ node nào hiện ra**, hãy **chạy lại câu lệnh dọn sạch tương ứng ở bảng trên** (có thể chạy thêm `pkill -9 -f "[w]alker_patrol.py"; ros2 daemon stop && ros2 daemon start`) cho tới khi `ros2 node list` **trống trơn 100%** rồi mới chạy `runros1` → `runros2` → `runros3`.

---

## 5. Xử lý sự cố thường gặp

| Triệu chứng | Cách khắc phục |
|---|---|
| Báo `Entity [medical_cart] already exists` hoặc `Detected jump back in time` | Còn tiến trình cũ chạy ngầm → làm theo **Mục 4** cho tới khi `ros2 node list` trống trơn. |
| Lệnh `runros1` báo `command not found` | Chạy `source ~/.bashrc` hoặc mở terminal mới. |
| Muốn tái tạo bản đồ sau khi sửa `hospital.world` | Chạy `python3 ~/ros2_ws/hospital_demo/build_exact_map.py`. |
| Quên dừng sau khi demo | Chạy `killros` (hoặc `distrobox stop -y ros2_autocar` nếu dùng Distrobox) và kiểm tra lại `ros2 node list`. |

