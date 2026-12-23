# Hướng dẫn chạy RBV1

Mọi lệnh chạy trong thư mục gói (`cd RBV1`). Dừng: bấm **Ctrl+C một lần** rồi chờ dòng `DONE`.

## 1. Vẽ bản đồ

**Trên robot** (bật driver 2 LiDAR + IMU trước, cùng `ROS_DOMAIN_ID`):

```bash
python3 run_mapping.py
```

1. Chờ dòng `RUNNING`. Để robot đứng yên ~10 s đầu.
2. Lái robot đi chậm khắp khu vực; nên quay lại chỗ đã đi để RTAB-Map nối vòng.
3. Xong bấm **Ctrl+C một lần**, chờ dòng `DONE` (10–30 s).

**Trên máy tính, từ dữ liệu có sẵn** (bag ROS 2):

```bash
python3 run_mapping.py --bag /duong/dan/thu_muc_bag
```

Bag phát xong thì bản đồ tự lưu. Có thể bấm Ctrl+C sớm hơn, bản đồ vẫn được lưu.

Kết quả: `~/RBV1_output/maps/<ngày_giờ>/`

| File | Nội dung |
|---|---|
| `map.pgm`, `map.yaml` | bản đồ 2D chuẩn ROS (Nav2 `map_server` nạp được), ô 0,05 m |
| `rtabmap.db` | cơ sở dữ liệu RTAB-Map, **cần cho định vị** |
| `start_pose.txt` | chỗ xuất phát trên bản đồ: `x y góc_độ` |
| `range_scale.txt` | hệ số hiệu chỉnh cự ly 2 LiDAR đã dùng khi vẽ (`trước sau`); định vị dùng lại đúng hệ số này |
| `optimized_trajectory.txt` | quỹ đạo robot đã tối ưu (TUM) |

## 2. Định vị

**Trên robot**: đặt robot **đúng chỗ + đúng hướng xuất phát** lúc vẽ bản đồ, rồi:

```bash
python3 run_localization.py                      # bản đồ mới nhất đã vẽ
python3 run_localization.py --map vkist_floor2   # bản đồ tầng 2 VKIST có trong RBV1.zip, không có trên GitHub (ảnh chỗ đặt robot: maps/vkist_floor2/start_pose.png)
python3 run_localization.py --map ~/RBV1_output/maps/20261105_101500   # bản đồ chỉ định
python3 run_localization.py 2.5 -1.0 90          # robot đặt ở chỗ khác: x (m) y (m) góc (độ) trên bản đồ
```

- Chờ dòng `RUNNING` (~10–40 s nạp bản đồ). Từ đó `/odom` và `/map` có, planner bắt đầu dùng được.
- Vị trí khai lệch khoảng ≤ 0,5 m / 10° thì tự sửa (đã thử: sau 1–20 s). Lệch nhiều hơn thì khai lại bằng `/initialpose`
  (RViz: nút "2D Pose Estimate") hoặc chạy lại với `X Y YAW`.
- Định vị **không thay đổi** bản đồ (RTAB-Map chỉ ghi thêm vài thông tin phụ vào `rtabmap.db`, số keyframe và cạnh
  giữ nguyên).

**Từ dữ liệu có sẵn:** `python3 run_localization.py --bag /duong/dan/bag [--map ...]`

## 3. Theo lệnh HMI

`python3 run_on_command.py --source <setup.bash của workspace HMI>` – xem [HMI_COMMANDS.md](HMI_COMMANDS.md).

## 4. Tuỳ chọn

| Tuỳ chọn | Ý nghĩa |
|---|---|
| `--bag DIR` | chạy dữ liệu có sẵn thay cho cảm biến thật (tự đặt `ROS_DOMAIN_ID=77` nếu chưa đặt) |
| `--rate R` | tốc độ phát bag (vd `0.5` cho máy yếu) |
| `--map DIR` \| `vkist_floor2` | (định vị) chọn bản đồ |
| `--output DIR` | (vẽ bản đồ) chọn thư mục lưu |
| `--no-display` | không mở cửa sổ bản đồ (nhẹ nhất; xem bản đồ từ laptop cùng mạng) |
| `--rviz` | xem bằng RViz thay cho cửa sổ bản đồ |
| `--rotate DEG`, `--fullscreen` | xoay bản đồ trên màn hình / toàn màn hình |
| `--loop on\|off` | bật/tắt nối vòng (mặc định bật) |
| `--config FILE` | file cấu hình khác |
| `--no-pin-cores` | không ghim FAST-LIO2 + RTAB-Map vào nhân CPU nhanh |

Biến môi trường:

| Biến | Mặc định | Ý nghĩa |
|---|---|---|
| `OUTPUT_DIR` | `~/RBV1_output` | thư mục bản đồ vẽ ra – nằm ngoài gói nên xoá/thay gói không mất bản đồ |
| `RUN_LOG` | `/tmp/rbv1_<chế độ>.log` | file nhận đầu ra của các node ROS 2 (ghi đè mỗi lượt) |
| `VKIST_WS` | `~/vkist_ws` | workspace chứa FAST-LIO2 đã build |
| `ROS_DOMAIN_ID` | 0 | phải giống driver / HMI / máy xem bản đồ |

## 5. Kiểm tra và xem bản đồ

Ở terminal khác (cùng `ROS_DOMAIN_ID`):

```bash
ros2 topic hz /odom
ros2 topic echo /odom --field pose.pose.position
ros2 topic echo /map --qos-durability transient_local --qos-reliability reliable --field info --once
```

Xem bản đồ từ laptop cùng mạng (cùng `ROS_DOMAIN_ID`, laptop có gói này):
`python3 src/nodes/map_viewer.py --ros-args -p rotation_deg:=-18.0` hoặc `rviz2 -d configs/rviz/map_view.rviz`.
