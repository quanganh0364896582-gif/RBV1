# Cấu hình, vận hành và giới hạn

## 1. File cấu hình – chỗ cần xem khi đổi robot

`configs/unitree_l2_dual_lidar.yaml` (các dòng đánh dấu ◄):

- `lidar1.topic`, `lidar2.topic`, `topics.imu`, `frames.imu`: tên topic / frame của driver.
- `lidar1.tf_base_to_lidar1`, `lidar2.tf_base_to_lidar2`, `frames.tf_base_to_imu`: vị trí lắp (m, rad).
  **Góc LiDAR sau (`lidar2...yaw`) rất nhạy:** lệch 0,5° là bản đồ cong rõ. Giá trị hiện tại `3.16515` (180° + 1,35°)
  hiệu chỉnh từ dữ liệu 15/10; dữ liệu 13/10 cần `3.1573` → giá đỡ có thể xê dịch, nên kiểm lại sau khi tháo lắp.
- `frames.publish_static_tf: true` vì robot không phát `/tf_static`. Nếu robot tự phát thì đặt `false`.
- `rtabmap.Grid/MaxObstacleHeight` (1,5 m): vật cao hơn không lên bản đồ 2D.
- `odom_ekf`: thông số robot_localization `ekf_node` phát `/odom` (tần số 25 Hz, cửa sổ xử lý trễ); tên khoá theo
  tài liệu ekf_node, ghi thêm khoá nào thì ghi đè mặc định của launch.

Muốn dùng cấu hình khác: chép file thành tên mới trong `configs/` rồi chạy với `--config configs/<tên>.yaml`.

## 2. Lưu ý vận hành

- Bật **driver trước**, cùng `ROS_DOMAIN_ID` với RBV1. Lệnh chạy tự chờ tới khi nhận được dữ liệu LiDAR + IMU.
- **Không chạy vẽ bản đồ và định vị cùng lúc**; không phát bag khác trùng tên topic khi đang dùng cảm biến thật.
- Bấm Ctrl+C **một lần**. Bấm nhiều lần không làm nhanh hơn (lần sau bị bỏ qua để lưu cho trọn).
- Máy robot cần CPU chạy đúng xung: nếu `grep MHz /proc/cpuinfo` lúc có tải chỉ ~400 MHz thì FAST-LIO2 không kịp,
  vị trí `/odom` bị trễ. Tắt bớt chương trình nặng khác hoặc dùng `--no-display`.
- **Không xoá `~/vkist_ws`** (FAST-LIO2 đã build nằm ở đó, ngoài thư mục gói). Bị xoá thì chạy lại
  `bash scripts/install_fastlio.sh`.
- Thay gói bằng bản mới: bản đồ ở `~/RBV1_output` (ngoài gói) nên không mất.

## 3. Khi có lỗi

Đầu ra của các node ROS 2 ghi vào `/tmp/rbv1_mapping.log` hoặc `/tmp/rbv1_localization.log` (ghi đè mỗi lượt;
đổi bằng biến `RUN_LOG`). Thông báo lỗi trên terminal chỉ tới file này.

## 4. Giới hạn đã biết

- Định vị cần vị trí ban đầu gần đúng (≤ ~0,5 m / 10°); chưa tự tìm lại vị trí khi bị đặt sai nhiều.
- Khi định vị sai, `/odom` vẫn phát (chưa có cảnh báo "mất định vị").
- `/odom` do robot_localization đoán tiếp theo con quay IMU: FAST-LIO2 chậm/dừng thì `/odom` vẫn phát (không có chốt
  ngừng phát khi vị trí cũ).
- Bản đồ toà lớn đi theo kiểu đi–về cùng đường (không khép vòng) vẫn có thể cong dần ở đầu xa. Bản đồ
  `maps/vkist_floor2` lệch so với bản vẽ mặt bằng tới vài mét ở cánh trên. Bản đồ vẫn nhất quán nên định vị vẫn bám được.
- Robot chạy trên sàn phẳng (FAST-LIO2 bị ép mặt phẳng); không dùng cho dốc / cầu thang.
