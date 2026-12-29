# Autocar – Follow-Me V2 / hướng dẫn chạy nhóm

> Phiên bản thử nghiệm trên ROS 2 Humble + Gazebo Classic 11 (Ubuntu 22.04). Không dùng cho xe thật. Giữ nguyên Delivery, Risk-Aware A*, bản đồ, cấu hình Nav2 và mô hình xe. Chưa xác nhận kết quả mô phỏng V2.

## 1. Phạm vi

- Ba mode `delivery`, `follow_me`, `standby` trên `/autocar/mode`.
- Chọn một trong `walker_1` ... `walker_4` bằng tham số `target` lúc chạy Mode Manager.
- Follow-Me: odometry của walker (ground truth mô phỏng), PID khoảng cách + bù vận tốc mục tiêu; khoảng cách tâm–tâm 1,10 m, tối đa 5 m, tốc độ tối đa 0,45 m/s, gia tốc tiến tối đa 0,30 m/s². Khi đi đường vòng tối đa 0,22 m/s. Không tự lùi.
- Khi đường đi bị chắn phía trước trên 5 giây mô phỏng, gọi `/compute_path_to_pose` với planner `GridBased` (Risk-Aware A*) để tính đường vòng. Mode Manager tự bám các điểm đường, không gửi action NavigateToPose trong Follow-Me. Không vô hiệu hóa LiDAR. Đường không hợp lệ hoặc không thoát được thì dừng; không bảo đảm thoát mọi tình huống. Không tự lái khi quá gần người hoặc vật cản.
- Walker ở chế độ demo chạy 0,25 m/s, dừng cuối đường 4,5 giây; có nhường xe. Topic `/<walker>/patrol_state` phân biệt `moving`, `task_pause`, `yielding`, `waiting_odom`. Chỉ `task_pause` và vận tốc mục tiêu thấp, cự ly phù hợp, đủ 3 giây mô phỏng mới tự Standby. Khi `yielding`, thử điều hướng xe sang bên để mở làn, giữ an toàn; hành lang không đủ rộng thì cần người vận hành đưa xe sang vị trí trống bằng Delivery.
- Chưa triển khai Euclidean Clustering/Kalman Filter; không được ghi đã nhận diện người từ LiDAR. LiDAR hiện dùng bảo vệ tránh va chạm. Standby mô phỏng bằng vận tốc 0, không chứng minh phanh điện từ thật. PID là vòng điều khiển khoảng cách trong Python, không phải PID motor ESP32. Các KPI cần đo trước khi ghi đã đạt.

## 2. Cài đặt đối với thành viên nhận nhánh đã commit

Clone hoặc checkout nhánh đã được nhóm duyệt. Không chạy installer V2 trên nhánh đã tích hợp. Thực hiện theo tài liệu cài đặt ROS/Gazebo gốc, cài dependencies của workspace (bao gồm nav2_msgs, tf2_ros, gazebo_ros, nav2_bringup).

```bash
cd ~/Autocar
source /opt/ros/humble/setup.bash
# Chỉ khi workspace mới hoặc chưa build source mới:
colcon build --symlink-install
source install/setup.bash
python3 hospital_demo/test_follow_v2.py
```

Nếu repo có dependencies chưa cài, xử lý theo README gốc. Không commit thư mục build/install/log, file .bak hoặc file lạ. Chỉ chạy một hệ thống ROS trên một máy.

## 3. Chạy từng terminal

**T1 – Gazebo server:**
```bash
cd ~/Autocar
source /opt/ros/humble/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch "$PWD/hospital_demo/hospital_dynamic.launch.py" cart_cmd_vel_topic:=/cmd_vel_cart follow_demo:=true
```
**T2 – Nav2:** sau khi /clock và /odom đã có dữ liệu.
```bash
cd ~/Autocar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true map:="$PWD/hospital_demo/map/hospital_map_exact.yaml" params_file:="$PWD/hospital_demo/hospital_cart_nav2_risk.yaml"
```
**T3 – RViz:**
```bash
source /opt/ros/humble/setup.bash
source ~/Autocar/install/setup.bash
ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true
```
Đặt 2D Pose Estimate nếu AMCL chưa được khởi tạo; xác nhận map và pose khớp Gazebo. Không tự đặt tọa độ khi chưa biết frame map.

**T4 – Mode Manager:**
```bash
cd ~/Autocar
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 hospital_demo/mode_manager.py --ros-args -p use_sim_time:=true -p target:=walker_3 -p desired_gap:=1.1 -p auto_standby:=true
```
**T5 – lệnh test:**
```bash
source /opt/ros/humble/setup.bash
source ~/Autocar/install/setup.bash
ros2 topic info /cmd_vel_cart -v
ros2 action list -t | grep compute_path_to_pose
ros2 topic echo /autocar/mode_status --once
```
Phải có một publisher Mode Manager và một subscriber diff_drive trên /cmd_vel_cart; không gửi Twist trực tiếp tới topic này. Mode Manager phải khởi động Standby. `compute_path_to_pose` phải là `nav2_msgs/action/ComputePathToPose`. Không đặt RViz goal khi Follow-Me/Standby.

**T6 – Gazebo GUI nếu chưa có:**
```bash
source /opt/ros/humble/setup.bash
source ~/Autocar/install/setup.bash
source /usr/share/gazebo/setup.sh
export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_RESOURCE_PATH="/usr/share/gazebo-11:/usr/share/gazebo-11/media:$GAZEBO_RESOURCE_PATH"
while IFS= read -r folder; do
    export GAZEBO_MODEL_PATH="$folder:$GAZEBO_MODEL_PATH"
done < <(find ~/Autocar/src -type d \( -name models -o -name fuel_models \))
gzclient --verbose
```
Nếu thiếu RAM, đóng RViz sau khi đã đưa xe đến gần walker, giữ server/Nav2/Mode Manager hoạt động.

## 4. Test thủ công theo thứ tự

1. Delivery: `ros2 topic pub --once /autocar/mode std_msgs/msg/String '{data: delivery}'`. Đợi mode active, dùng Nav2 Goal đưa xe đến gần walker_3 (2–3 m, cùng hành lang, ưu tiên phía sau, không chắn lối).
2. Follow-Me: `ros2 topic pub --once /autocar/mode std_msgs/msg/String '{data: follow_me}'`. Theo dõi Gazebo, `ros2 topic echo /autocar/mode_status`, `/autocar/follow_distance`, `/walker_3/patrol_state`, `/cmd_vel_cart`, `/odom`. Kiểm tra cự ly và không tiếp xúc. Không coi `following` là bằng chứng xe thực sự chạy.
3. Standby tự động: khi walker dừng cuối đường (`task_pause`) và trong phạm vi 0,90–1,25 m, đợi ít nhất 3 giây **mô phỏng**. Mong đợi `standby | target_stopped_3_sim_seconds` và vận tốc thực tế gần 0. Khi walker nhường xe (`yielding`) không nên tự Standby theo lý do này. Sau Standby phải bật Follow-Me lại khi an toàn.
4. Đường vòng: chọn kịch bản vật cản phía trước, cùng khoảng cách 1,2–5 m. Không cố đặt xe sát tường hoặc cố ý gây va chạm. Quan sát `obstacle_stop` rồi `detour_planning`, `detour_path_ready`/`detour_align`/`detour_following` nếu có đường hợp lệ. Kiểm tra `/risk_map` và đường trong RViz, xác nhận xe thực sự đi vòng không va chạm. Nếu `obstacle_stop_near`, `blocked_manual_reposition`, `planner_or_tf_unavailable` thì xe dừng; không hạ ngưỡng an toàn để ép xe chạy. Dùng Delivery để chuyển xe đến điểm trống nếu cần.
5. Bế tắc: khi `patrol_state=yielding`, xe giữ khoảng cách, thử tính đường sang bên sau 5 giây mô phỏng. Nếu không có đường an toàn, dừng và yêu cầu bố trí lại; không bỏ cơ chế nhường xe. Kiểm chứng walker tiếp tục đi khi xe đã ra khỏi làn.
6. Standby thủ công trong lúc xe đang chạy: `ros2 topic pub --once /autocar/mode std_msgs/msg/String '{data: standby}'`. Xác nhận `/cmd_vel_cart` bằng 0 và vận tốc `/odom` gần 0. Nếu đang tính đường vòng, kết quả action cũ không được dùng sau khi chuyển mode.
7. Chuyển Delivery, đặt Nav2 Goal mới. Kiểm tra Risk-Aware A* hoạt động như cũ. Không dùng goal cũ.
8. Đổi walker: chuyển Standby, chờ xe dừng, Ctrl+C T4 và chạy lại T4 với `-p target:=walker_1` (hoặc 2/3/4). Không cần khởi động Gazebo. Kiểm thử lần lượt tất cả.

## 5. Ghi nhận kết quả

| Hạng mục | Kết quả mong đợi | Kết quả đo trên VM |
|---|---|---|
| PID, giới hạn vận tốc, kiểm tra tuyến | 16 unit tests PASS | |
| Delivery hồi quy | Xe đến đích | |
| Follow-Me | Di chuyển theo walker | |
| Cự ly | 0,8–1,2 m theo thiết kế khi bám ổn định | |
| Nhường đường | Không tiếp xúc, walker tiếp tục khi trống | |
| Đường vòng | Có đường hợp lệ thì xe đi vòng an toàn | |
| Bế tắc | Thoát nếu đủ khoảng trống, nếu không giữ dừng | |
| Auto Standby | Đúng task_pause, đủ 3 s mô phỏng | |
| Standby khi đang tính đường | Dừng, không dùng kết quả cũ | |
| Đổi walker | Cả bốn chạy theo từng lần | |

Không ghi PASS cho các dòng chưa thực hiện. V2 không chứng minh KPI 0% va chạm hay độ lệch chuẩn 0,15 m.

## 6. GitHub – người tích hợp

Sau khi test và xem `git diff`, tạo nhánh riêng; không force push, không push thẳng main. Với workspace đã chỉnh như Khánh Linh:

```bash
cd ~/Autocar
git status --short
git remote -v
git switch -c feature/follow-me-v2
# Nếu nhánh đã tồn tại, dùng git switch feature/follow-me-v2.
git add hospital_demo/mode_manager.py hospital_demo/follow_v2.py hospital_demo/walker_patrol.py hospital_demo/hospital_dynamic.launch.py hospital_demo/test_follow_v2.py hospital_demo/README_MODES.md src/medical_cart_description/launch/hospital_cart.launch.py src/medical_cart_description/urdf/medical_cart.urdf.xacro
git diff --cached --check
git diff --cached --stat
# Đọc diff trước khi commit:
git diff --cached
git commit -m "Improve Follow-Me PID, safe detours and standby handling"
git push -u origin feature/follow-me-v2
```

Nhóm tạo Pull Request và review trước khi merge. Các thành viên có workspace sạch có thể `git fetch origin`, `git switch -c feature/follow-me-v2 --track origin/feature/follow-me-v2`, sau đó build (nếu cần) và chạy theo mục 2–4. Nếu có sửa local, không reset/hard hoặc checkout ghi đè; commit/stash phần riêng theo quy trình nhóm trước. Nếu push bị từ chối quyền truy cập, xin quyền hoặc fork; không gửi token/mật khẩu vào chat.

## V2.1 – Adaptive yield detour

Bản vá chỉ thay `follow_v2.py`, test và bổ sung README; không thay đổi Nav2, Risk-Aware A*, các launch, world, walker hoặc cấu hình 1,1 m / 5 m. Giữ nguyên điều kiện Auto Standby và các chặn LiDAR hiện có. Dùng 12 điểm thử theo cả hai phía làn tuần tra, ưu tiên điểm gần; điểm cuối tuyến nhường phải lệch ít nhất 1,05 m khỏi trục của walker. Đây là kiểm tra hình học theo trục tuần tra, không phải chứng nhận va chạm. Nếu walker bắt đầu đi lại, xe dừng chờ người đi qua và đang đi xa dần, rồi mới thử bám tiếp. Nếu không thể nhường an toàn, giữ dừng; dùng Delivery đặt goal mới để bố trí lại. Không nới ngưỡng LiDAR.

Sau khi Standby và Ctrl+C ở T4, giải nén gói V2.1; chạy `python3 install_follow_v21.py --workspace ~/Autocar --check`, rồi bỏ `--check` nếu PASS. Khởi động lại T4 bằng lệnh V2 cũ, không cần build hay restart Gazebo/Nav2. Test `python3 hospital_demo/test_follow_v2.py` (23 kiểm thử logic, chưa phải test Gazebo). Các mục khởi động, test hồi quy và GitHub phía trên vẫn áp dụng; số test hiện là 23 thay vì 16.

Khi gặp bế tắc: theo dõi `/autocar/mode_status`, `/walker_3/patrol_state`, `/autocar/follow_distance`, và log T4 `V2.1: candidate ...`, `accepted path`, `rejected plan` hoặc `planner result status`. Các trạng thái mới `waiting_for_walker_to_pass`, `yield_passed_resume`, `target_waiting_patrol_state`. Phải xác nhận xe thực sự đi vòng, người đi tiếp và xe bám lại; không chỉ dựa vào planner SUCCEEDED. Nếu gần tường, người quá gần, dữ liệu cũ hoặc không còn đường phù hợp thì dừng vẫn là kết quả an toàn. Khôi phục khi cần: Standby, dừng T4, sao chép `hospital_demo/follow_v2.py`, `test_follow_v2.py`, `README_MODES.md` từ đúng thư mục backup mà installer in ra, rồi chạy lại T4.

Chưa thực hiện LiDAR leg clustering hoặc Kalman; odometry walker vẫn là nguồn vị trí. Đây là mô phỏng, không dùng cho xe y tế thật. Không báo cáo KPI đã đạt nếu chưa đo.

## V2.2 – Close-range recovery and auto resume

**Phạm vi:** chỉ Follow-Me và Standby, không đổi Delivery, Risk-Aware A*, LiDAR, walker, bản đồ, launch, URDF hoặc slide/báo cáo. Chỉ dùng trong Gazebo, không dùng cho xe y tế thật. V2.2 thay mode_manager.py, follow_v2.py, test_follow_v2.py và bổ sung README.

- Ngưỡng Follow-Me thông thường giữ 1,05 m (với desired_gap=1,1), tầm 5 m. Nếu walker báo `yielding` và khoảng cách còn ít nhất 0,90 m, được thử tuyến nhường ra xa người; từng đoạn gần người không được giảm khoảng cách. Tốc độ phục hồi gần người ≤0,12 m/s; không tự lùi. LiDAR 2D/3D, freshness, watchdog và kiểm tra tuyến vẫn chặn chuyển động. Dưới 0,90 m hoặc không có lối hợp lệ phải dừng. Đây là khoảng cách tâm–tâm mô phỏng, không phải chứng nhận an toàn.
- Khi `task_pause` đủ 3 giây mô phỏng, chuyển Standby. Nếu `auto_resume:=true` (mặc định), chỉ Standby tự động mới được quyền quay lại Follow-Me: walker `moving` và tốc độ >0,06 m/s, khoảng cách hợp lệ, dữ liệu tươi, không có cờ chặn LiDAR hoặc goal Nav2 đang chạy, điều kiện liên tục ít nhất 0,5 giây mô phỏng. Chuyển qua cơ chế hủy goal hiện có. Lệnh Standby thủ công kể cả khi đang Standby, đổi mode, reset đồng hồ hoặc phát hiện mục tiêu ngoài 5 m sẽ hủy quyền đó. Có thể tắt bằng `-p auto_resume:=false`.
- Vẫn theo dõi bằng odometry walker; chưa có LiDAR leg clustering/Kalman. Không báo cáo đã triển khai các thuật toán này. Không tuyên bố phanh vật lý, không cam kết thoát mọi bế tắc.

### Cài bản vá trên V2.1 đang chạy

T5 gửi `standby`, xác nhận `/cmd_vel_cart` bằng 0, rồi Ctrl+C T4. Giữ nguyên Gazebo/Nav2/RViz. Giải nén ZIP, chạy `python3 install_follow_v22.py --workspace ~/Autocar --check`, nếu PASS bỏ `--check` để cài. `cd ~/Autocar && python3 hospital_demo/test_follow_v2.py`. Chỉ restart T4. Không build lại workspace nếu các gói đã được build ở V2.1. Backup nằm ngoài repo; ghi lại đường dẫn installer in ra. Khi cần rollback, dừng T4 sau Standby, khôi phục các file trong backup đúng đường dẫn tương đối, chạy lại T4 (bỏ tham số auto_resume).

### Chạy T4 trên nhánh V2.2

```bash
cd ~/Autocar
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 hospital_demo/mode_manager.py --ros-args -p use_sim_time:=true -p target:=walker_3 -p desired_gap:=1.1 -p auto_standby:=true -p auto_resume:=true
```

T1, T2, T3, T5, T6 xem hướng dẫn ở trên. Nếu nhóm checkout nhánh đã chứa code V2.2 thì KHÔNG chạy installer. Build workspace mới theo mục 2. T5 chỉ gửi mode, không publish trực tiếp `/cmd_vel_cart`.

### Checklist nghiệm thu Gazebo (ghi kết quả thật)

| ID | Test | Điều kiện đạt | Kết quả V2.2 trên VM |
|---|---|---|---|
| A | Close-range recovery walker_3 | Khi `yielding` tại khoảng 1,0448 m, thử đường ra xa; nếu có lối xe né không tiếp xúc, walker đi tiếp, xe bám lại; nếu không có lối dừng an toàn, ghi lý do | Chưa test |
| B | Auto Standby | task_pause, gần đúng cự ly, >=3 s sim; tốc độ xe về 0 | Chưa test |
| C | Auto Resume | Walker moving lại, đủ điều kiện an toàn, xe tự chuyển follow_me | Chưa test |
| D | Manual Standby khi auto-standby | Gửi standby ngay sau B; walker đi tiếp nhưng xe vẫn đứng, cả Twist và odom xác nhận | Chưa test |
| E | Manual Standby khi đi vòng | Hủy tuyến, Twist=0, odom gần 0; kết quả action cũ không làm xe chạy | Chưa test |
| F | Tường chắn | obstacle_stop ≥5 s sim, lập đường; đi vòng nếu hợp lệ, dừng nếu không | Chưa test |
| G | Walker_1/2/3/4 | Đổi target bằng restart T4 khi đã Standby; từng walker bám ổn định, không tiếp xúc; ghi khoảng cách | Chưa test |
| H | Delivery hồi quy | Chuyển delivery, goal RViz mới, tới đích | Chưa test |
| I | Mất dữ liệu/tạm dừng mô phỏng | Dừng an toàn, không tự chạy do dữ liệu cũ | Chưa test |

Đo bằng `/autocar/mode_status`, `/autocar/follow_distance`, `/<walker>/patrol_state`, `/cmd_vel_cart`, `/odom`; thời gian mô phỏng đọc `/clock`. Các trạng thái bổ sung `close_recovery_wait`, `close_recovery_align`, `close_recovery_moving`, `auto_resume_requested`, `auto_resume_out_of_range`. `blocked_manual_reposition` không phải PASS tự thoát bế tắc; là dừng an toàn cần bố trí lại. Không ép xe đi xuyên vật cản. Chỉ dùng Delivery đặt goal hợp lệ khi cần bố trí lại.

### Bàn giao

Sau khi test và review diff, dùng lệnh Git ở mục 6, nhưng nhánh `feature/follow-me-v22` và commit `Complete Follow-Me and Standby recovery`. Nếu đã có nhánh làm việc của bạn, dùng nhánh đó thay vì tạo nhánh trùng; kiểm tra upstream trước. Không force-push, không commit build/install/log/.bak. Nhóm fetch và checkout nhánh sau khi push; tạo PR để merge theo quy trình nhóm. Chưa push từ môi trường ChatGPT.

## V2.3 – Smart Standby

Cài trực tiếp từ V2.1 hoặc V2.2 (không cần cài V2.2 trước). Chỉ dành cho Gazebo. V2.3 sửa bế tắc do walker quay đầu sau Auto Standby: khi `yielding` liên tục >=0,5 giây mô phỏng, còn quyền auto_resume và dữ liệu tươi, khoảng cách 0,90–5 m, không có vật cản vùng near hoặc Nav2 goal đang hoạt động, chuyển lại Follow-Me qua cơ chế hủy goal hiện có. Trạng thái `auto_resume_yield_recovery` chỉ là yêu cầu chuyển mode, không phải lệnh di chuyển; dùng cơ chế lập đường và kiểm tra LiDAR V2.2. Front scan vẫn chặn tiến khi đi vòng. Không nới ngưỡng an toàn, không chỉnh walker. Standby thủ công hủy quyền tự chạy kể cả khi xe đã Auto Standby. Tắt auto_resume nếu không muốn xe tự quay lại Follow-Me. Không tự kích hoạt lại sau restart manager.

Cài: gửi standby, xác nhận Twist=0, Ctrl+C T4; `python3 install_follow_v23.py --workspace ~/Autocar --check`, nếu PASS chạy lại bỏ --check. Chạy test_follow_v2.py trong hospital_demo. Restart T4 theo V2.2. Không cần restart Gazebo/Nav2. Kích hoạt follow_me thủ công một lần. Test thêm: task_pause -> Auto Standby -> yielding -> auto_resume_yield_recovery -> detour; xác nhận walker đi lại và xe tiếp tục bám. Test Standby thủ công trong cùng tình huống, xe phải đứng yên. Không có đường an toàn thì dừng, không ép di chuyển. Ghi kết quả Gazebo thực tế trước khi push. Unit test không chứng minh tránh va chạm thực tế.
