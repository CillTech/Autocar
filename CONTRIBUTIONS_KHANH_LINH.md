# ĐÓNG GÓP ĐỒ ÁN AUTOCAR - KHÁNH LINH

## 1. Các công việc thực hiện
- Tích hợp và quản lý Delivery, Follow-Me, Standby.
- Xây dựng bộ điều khiển PID cho Follow-Me.
- Duy trì khoảng cách bám mục tiêu 1,1 m.
- Thiết lập phạm vi bám tối đa 5 m.
- Hỗ trợ lựa chọn 4 walker trong bệnh viện.
- Cải tiến cơ chế nhường đường giữa xe và người.
- Tích hợp Risk-Aware A* để lập đường vòng.
- Xử lý tình trạng bế tắc giữa xe và walker.
- Phát triển Auto Standby, Auto Resume và Smart Standby.
- Bổ sung hướng dẫn sử dụng và kiểm thử.

## 2. Kết quả thực nghiệm
- Đã chạy thử Delivery, Follow-Me và Standby.
- Risk-Aware A* đã lập đường thành công.
- Xe đã thực hiện né sang bên để walker tiếp tục đi.
- Auto Standby sau 3 giây đã hoạt động.
- Auto Resume và Smart Standby cần xác nhận thêm trên Gazebo.
- Xử lý kẹt tường cần kiểm thử thêm.

## 3. Hướng dẫn sử dụng
Xem hospital_demo/README_MODES.md.

## 4. Phạm vi thay đổi
- Giữ nguyên thuật toán Risk-Aware A* gốc.
- Giữ nguyên mô hình bệnh viện và xe.
- Không thay đổi slide và báo cáo của nhóm.
