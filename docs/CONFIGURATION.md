# Cấu hình, vận hành và giới hạn

## 1. File cấu hình – chỗ cần xem khi đổi robot

`configs/unitree_l2_dual_lidar.yaml` (các dòng đánh dấu ◄):

- `lidar1.topic`, `lidar2.topic`, `topics.imu`, `frames.imu`: tên topic / frame của driver.
- `lidar1.tf_base_to_lidar1`, `lidar2.tf_base_to_lidar2`, `frames.tf_base_to_imu`: vị trí lắp (m, rad).
  **Góc LiDAR sau (`lidar2...yaw`) rất nhạy:** lệch 0,5° là bản đồ cong rõ. Giá trị hiện tại `3.16515` (180° + 1,35°)
  hiệu chỉnh từ dữ liệu 15/10; dữ liệu 13/10 cần `3.1573` → giá đỡ có thể xê dịch, nên kiểm lại sau khi tháo lắp.
- `lidar1.range_scale`, `lidar2.range_scale` (hiện `1.018`): hệ số hiệu chỉnh cự ly của từng LiDAR. Không có hệ số này
  thì bản đồ **ngắn khoảng 1,6–2 %** khi robot chạy: hàng cột sảnh tầng 1 (bản vẽ 7,8 m/nhịp) ra 0,982–0,984, và ra
  0,998–1,002 khi đặt `1.018`. Bản đồ tầng 2 khi đó trùng bản vẽ (cánh trên lệch 2–11 cm thay vì 1–1,6 m).
  Hệ số này được **lưu cùng bản đồ** (`range_scale.txt`); khi định vị, gói dùng đúng hệ số của bản đồ. Bản đồ cũ
  không có file thì dùng `1.0`, như lúc vẽ. Đo bằng dữ liệu 20/11; dữ liệu 15/10 cần khoảng `1.009`, nên **cần đo lại
  khi thay, lau hoặc tháo lắp LiDAR**: chạy một vòng sảnh tầng 1 rồi so khoảng cách cột (nhóm SLAM có công cụ).
- `rtabmap.RGBD/ProximityPathMaxNeighbors: "5"` (vẽ bản đồ): khi tìm chỗ cũ, ghép 5 lần quét lân cận để ICP có thêm chi tiết
  (cửa, đầu tường), nên ít trượt dọc hành lang dài. Bag 20/11 11:07: 7/9 lượt không trượt (0,02–0,05 m), 2 lượt còn
  trượt 0,45–0,72 m; không có thì 2/4 lượt trượt 0,46–0,53 m. Chỉ có tác dụng khi `range_scale` đúng. Định vị giữ `1`
  (mục `localization_lite`).
- Ngưỡng loại nối vòng khi vẽ bản đồ `RGBD/OptimizeMaxError` = `2.5` (đặt trong launch; định vị giữ `1`). Khi robot
  quay lại hành lang dài đã trôi 0,5–0,9 m, ngưỡng `2` loại hết các mối nối mới (dù đúng) nên hành lang bị vẽ 2 lần.
- `rtabmap.GridGlobal/FootprintRadius: "0.3"` (m): ô vuông quanh mỗi chỗ robot đã đứng luôn được đánh dấu trống, nên
  **vệt người đi theo sau robot bị xoá ngay lúc quét** (cả `/map` đang phát lẫn `map.pgm` lưu ra). Tham số có sẵn của
  RTAB-Map (mặc định 0 = tắt). Bag 20/11 11:07: ô vật cản nằm trên đường robot đi giảm khoảng 1.530 → 262; tường xa
  đường đi giữ 100 %, vật cản cách đường 0,3–0,8 m giữ 99,6 %; độ trượt và số nối vòng không đổi (vị trí, định vị không
  dùng lưới 2D). `0.4` xoá sạch hơn (còn 28 ô) nhưng có thể gọt góc khung cửa robot đi sát dưới 0,6 m. Không xoá vệt
  người đi lệch hẳn sang bên hoặc người khác đi lại.
- `frames.publish_static_tf: true` vì robot không phát `/tf_static`. Nếu robot tự phát thì đặt `false`.
- `rtabmap.Grid/MaxObstacleHeight` (1,5 m): vật cao hơn không lên bản đồ 2D.
- `odom_ekf`: thông số robot_localization `ekf_node` phát `/odom` (tần số 25 Hz, cửa sổ xử lý trễ); tên khoá theo
  tài liệu ekf_node, ghi thêm khoá nào thì ghi đè mặc định của launch.

Muốn dùng cấu hình khác: chép file thành tên mới trong `configs/` rồi chạy với `--config configs/<tên>.yaml`.

**Bảng đổi tên khoá** – chỉ cần khi còn dùng file cấu hình trước 16/12/2026 (khoá tiếng Việt):

| Khoá cũ | Khoá mới |
|---|---|
| `lio.mode: truc_tiep` | `lio.mode: direct` |
| `lio.hai_lidar` | `lio.dual_lidar` |
| `lio.may_diem_fastlio` | `lio.use_fastlio_cloud` |
| `lio.omp_cho` | `lio.omp_wait_policy` |
| `lio.odom_tren_ban_do` | `lio.odom_in_map_frame` |
| `lio.fastlio.mapping.ep_mat_phang` | `lio.fastlio.mapping.planar_constraint` (launch tự đổi sang tên tham số đã biên dịch trong FAST-LIO) |
| `loop_closure.che_do: bat` / `tat` | `loop_closure.enabled: true` / `false` |
| `dinh_vi_nhe` (và `dinh_vi_nhe.bat`) | `localization_lite` (và `localization_lite.enabled`) |

Tham số launch `che_do_loop:=bat|tat` → `loop:=on|off`. Tham số cửa sổ bản đồ: `xoay` → `rotation_deg`,
`toan_man_hinh` → `fullscreen`, `quy_dao` → `show_trajectory`, `khung_hinh` → `frame_rate`. Bỏ các tuỳ chọn dòng lệnh
tiếng Việt (`--ban-do`, `--ra`, `--khong-hien`, `--nhe`, `--xoay`, `--toan-man-hinh`): dùng `--map`, `--output`,
`--no-display`, `--rotate`, `--fullscreen`.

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
  `maps/vkist_floor2` (vẽ 15/10, chưa có `range_scale`) lệch so với bản vẽ mặt bằng tới vài mét ở cánh trên. Bản đồ vẫn
  nhất quán nên định vị vẫn bám được. Nên vẽ lại bằng cấu hình hiện tại, đi một vòng kín.
- Vẽ bản đồ: khoảng 2/9 lượt còn trượt 0,45–0,72 m dọc hành lang dài khi robot quay lại chỗ đó mà đã trôi > ~0,6 m
  (mối nối mới bị ngưỡng `OptimizeMaxError` loại). Lúc thu dữ liệu nên đi chậm và dừng 2–3 s ở đầu hành lang dài.
- Hệ số `range_scale` phụ thuộc tình trạng cảm biến (từ 13/11 LiDAR trước mất điểm phía trên); đổi tình trạng thì đo lại.
- Robot chạy trên sàn phẳng (FAST-LIO2 bị ép mặt phẳng); không dùng cho dốc / cầu thang.
