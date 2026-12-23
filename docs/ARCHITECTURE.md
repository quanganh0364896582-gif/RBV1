# Kiến trúc RBV1

Từ nào chưa rõ: xem [GLOSSARY.md](GLOSSARY.md).

## 1. Pipeline

```
 DRIVER ROBOT                          RBV1
 /lidar_front/points ──┐
                       ├─► dual_lidar_merger ──► /lidar_lio/points ──┐
 /lidar_rear/points ───┘   (ghép 2 LiDAR, giữ                         │
                            thời gian từng điểm)                      ▼
 /imu/data_raw ────────────────────────────────────────────────► FAST-LIO2 ──► vị trí 12 Hz
                                                                 (odometry       (TF camera_init → body)
                                                                  LiDAR + IMU)   + lần quét đã sửa méo
                                                                      │
                                                                      ▼
                                                                  RTAB-Map ─────► /map (lưới 2D 5 cm)
                                                             (keyframe ~1 Hz,     TF map → camera_init
                                                              nối vòng LiDAR,     rtabmap.db, map.pgm
                                                              lưới 2D; định vị)
                                                                      │
                                                                      ▼
                                  fastlio_odom_relay ──► robot_localization ─► /odom 25 Hz
                                  (vị trí FAST-LIO2 →    (EKF: FAST-LIO2 +     (map → base_link + vận tốc)
                                   khung base_link)       con quay IMU)
```

- **FAST-LIO2** đo đường nhanh, chính xác trong ngắn hạn nhưng trôi dần theo quãng đường.
- **RTAB-Map** sửa trôi: nhận ra chỗ cũ bằng LiDAR (nối vòng), dựng bản đồ 2D. Khi định vị, RTAB-Map so lần quét hiện tại
  với bản đồ đã lưu (~1 lần/giây) và sửa phần lệch.
- **robot_localization (EKF)** ghép vị trí FAST-LIO2 (đã đổi sang `base_link` bằng `fastlio_odom_relay`) với con quay IMU,
  đổi sang khung `map` bằng phần sửa của RTAB-Map (TF `map → camera_init`) → `/odom` 25 Hz, đoán tới giờ hiện tại.

Luồng gọi khi chạy một lệnh:

```
run_mapping.py / run_localization.py
   └─► src/pipeline/launcher.py       kiểm FAST-LIO2, chọn thư mục bản đồ, chờ driver
         └─► src/pipeline/run_pipeline.sh   mở cửa sổ, Ctrl+C → lưu bản đồ → tắt an toàn
               └─► launch/slam_localization.launch.py   các node ROS 2 theo configs/unitree_l2_dual_lidar.yaml

run_on_command.py
   └─► src/pipeline/command_listener.py   nghe /cmd_in + /map_name + /selected_map → gọi run_mapping.py / run_localization.py
```

**Đọc code từ đâu:** theo đúng thứ tự gọi ở trên. Trong `slam_localization.launch.py`, bắt đầu từ hàm `launch_setup()`
ở cuối file; mỗi hàm nó gọi lo một phần:

| Hàm | Việc |
|---|---|
| `load_config`, `resolve_settings` | đọc yaml, tính các lựa chọn dùng chung |
| `rtabmap_node` | RTAB-Map: nối vòng, `/map`, định vị |
| `sensor_tf_nodes` | vị trí lắp LiDAR, IMU |
| `fastlio_nodes` | ghép 2 LiDAR + FAST-LIO2 |
| `odometry_nodes` | EKF phát `/odom` |
| `icp_odometry_node`, `fallback_lidar_nodes`, `fallback_imu_nodes` | đường dự phòng, cấu hình mặc định không dùng |

## 2. Thư mục và file

| File / thư mục | Vai trò | Nguồn |
|---|---|---|
| `run_mapping.py` | lệnh vẽ bản đồ | tự viết |
| `run_localization.py` | lệnh định vị | tự viết |
| `run_on_command.py` | vẽ bản đồ / định vị theo lệnh HMI (`/cmd_in`, `/map_name`, `/selected_map`) | tự viết |
| `configs/unitree_l2_dual_lidar.yaml` | **toàn bộ thông số** (topic, vị trí lắp cảm biến, FAST-LIO2, RTAB-Map, bản đồ 2D) | tự viết |
| `configs/rviz/map_view.rviz` | cấu hình RViz để xem `/map`, `/odom` | tự viết |
| `launch/slam_localization.launch.py` | khởi động các node ROS 2 theo file cấu hình | điều chỉnh từ GitHub `rtabmap_ros/rtabmap_examples/launch/lidar3d.launch.py` |
| `src/pipeline/launcher.py` | phần chung của 2 lệnh chạy: tuỳ chọn, kiểm FAST-LIO2, thư mục bản đồ, chờ driver | tự viết |
| `src/pipeline/run_pipeline.sh` | khởi động node, mở cửa sổ, Ctrl+C → lưu bản đồ → tắt an toàn | tự viết |
| `src/pipeline/command_listener.py` | phần chính của `run_on_command.py` | tự viết |
| `src/nodes/dual_lidar_merger.py` | ghép LiDAR sau vào khung LiDAR trước cho FAST-LIO2 | tự viết |
| `src/nodes/fastlio_odom_relay.py` | đổi `/Odometry` FAST-LIO2 từ khung body (IMU) sang `base_link` cho EKF | tự viết |
| `src/nodes/map_viewer.py` | cửa sổ xem bản đồ + robot trực tiếp (Qt) | tự viết |
| `scripts/install_fastlio.sh` | tải + vá + build FAST-LIO2 vào `~/vkist_ws` (1 lần; lệnh chạy tự gọi nếu thiếu) | tự viết |
| `scripts/fastlio_patches/patch_planar_constraint.py` | vá FAST-LIO2: ép chạy trên mặt phẳng (z = 0, không nghiêng) | điều chỉnh GitHub |
| `scripts/fastlio_patches/patch_lightweight.py` | vá FAST-LIO2: nhẹ hơn + đưa lần quét đã sửa méo cho RTAB-Map | điều chỉnh GitHub |
| `maps/vkist_floor2/` | bản đồ tầng 2 toà VKIST đã vẽ sẵn; không có trên GitHub, nằm trong `RBV1.zip` | kết quả |

Phần mềm GitHub dùng (không sửa, trừ FAST-LIO2):
[RTAB-Map](https://github.com/introlab/rtabmap_ros) (cài bằng apt, BSD),
[robot_localization](https://github.com/cra-ros-pkg/robot_localization) `ekf_node` (cài bằng apt, BSD; phát `/odom`),
[FAST-LIO2](https://github.com/hku-mars/FAST_LIO) nhánh ROS2 `a4743b09` (GPL-2.0, `scripts/install_fastlio.sh` tự tải + vá),
[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) + [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)
(MIT, chỉ để FAST-LIO2 build được).

## 3. Topic

| Topic | Kiểu | Hướng | Ghi chú |
|---|---|---|---|
| `/lidar_front/points`, `/lidar_rear/points` | `sensor_msgs/PointCloud2` | vào | Unitree L2, cần trường `time` từng điểm |
| `/imu/data_raw` | `sensor_msgs/Imu` | vào | gia tốc + con quay (không cần hướng) |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | vào | khai lại vị trí khi định vị |
| `/cmd_in`, `/map_name`, `/selected_map` | `robot_hmi_msgs/msg/CmdIn`, `std_msgs/String` ×2 | vào | chỉ khi dùng `run_on_command.py` ([HMI_COMMANDS.md](HMI_COMMANDS.md)) |
| **`/odom`** | `nav_msgs/Odometry` | ra | **25 Hz** (robot_localization), `map → base_link`, có vận tốc; giờ trong gói = giờ phát |
| **`/map`** | `nav_msgs/OccupancyGrid` | ra | RELIABLE + **TRANSIENT_LOCAL**; vẽ bản đồ: ~1 Hz, lớn dần; định vị: phát 1 lần (bên nghe vào sau vẫn nhận) |
| `/tf`, `/tf_static` | TF | ra | `map → camera_init → body → base_link`; vị trí lắp LiDAR/IMU |

Topic phụ của RTAB-Map / FAST-LIO2 (rỗng) được đổi tên sang `/_vkist/...` để ẩn khỏi `ros2 topic list`
(xem: `ros2 topic list --include-hidden-topics`).
