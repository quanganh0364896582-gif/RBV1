# RBV1 – LiDAR SLAM & Localization cho robot VKIST

> Mới xem dự án? Đọc trang này, rồi [bảng thuật ngữ](docs/GLOSSARY.md), rồi [kiến trúc](docs/ARCHITECTURE.md).

Vẽ bản đồ 2D và định vị robot (2 LiDAR Unitree L2 + IMU HWT905) bằng **FAST-LIO2 + RTAB-Map**, `/odom` do
**robot_localization (EKF)** phát, trên Ubuntu 24.04, ROS 2 Jazzy.

| Việc | Lệnh | Kết quả |
|---|---|---|
| **Vẽ bản đồ** (SLAM) | `python3 run_mapping.py` | bản đồ 2D `map.pgm/.yaml` + `rtabmap.db` |
| **Định vị** trên bản đồ đã vẽ | `python3 run_localization.py` | `/odom` 25 Hz + `/map` cho planner |
| **Theo lệnh HMI** (`/cmd_in`, `/map_name`, `/selected_map`) | `python3 run_on_command.py --source <workspace HMI>` | `SLAM` → vẽ, `STOP` → lưu, `AUTO` → định vị |

Cả 3 lệnh phát `/map` và `/odom` cùng tên, cùng kiểu để planner / màn hình dùng chung.
Dừng: bấm **Ctrl+C một lần** rồi chờ dòng `DONE` (khi vẽ, bản đồ tự lưu).

## Cấu trúc

```
RBV1/
├── configs/
│   ├── unitree_l2_dual_lidar.yaml   # toàn bộ thông số: topic, vị trí lắp cảm biến, FAST-LIO2, RTAB-Map, bản đồ 2D
│   └── rviz/map_view.rviz           # cấu hình RViz xem /map, /odom
├── launch/
│   └── slam_localization.launch.py  # khởi động các node ROS 2 theo file cấu hình
├── maps/
│   └── vkist_floor2/                # bản đồ tầng 2 toà VKIST vẽ sẵn – KHÔNG có trên GitHub (xem dưới)
├── src/
│   ├── nodes/                       # node ROS 2 của gói
│   │   ├── dual_lidar_merger.py     #   ghép LiDAR sau vào khung LiDAR trước
│   │   ├── fastlio_odom_relay.py    #   vị trí FAST-LIO2 → khung base_link cho EKF /odom
│   │   └── map_viewer.py            #   cửa sổ xem bản đồ + robot
│   └── pipeline/                    # điều phối
│       ├── launcher.py              #   phần chung của các lệnh chạy
│       ├── run_pipeline.sh          #   khởi động, lưu bản đồ, tắt an toàn
│       └── command_listener.py      #   nghe lệnh HMI
├── scripts/
│   ├── install_fastlio.sh           # tải + vá + build FAST-LIO2 (1 lần)
│   └── fastlio_patches/             # 2 bản vá FAST-LIO2
├── docs/                            # tài liệu chi tiết
├── run_mapping.py                   # lệnh vẽ bản đồ
├── run_localization.py              # lệnh định vị
├── run_on_command.py                # lệnh theo HMI
├── requirements.txt                 # phần mềm cần cài
└── README.md
```

Bản đồ vẽ ra ghi **ngoài gói**, ở `~/RBV1_output/maps/<tên hoặc ngày_giờ>/` (đổi gốc bằng biến `OUTPUT_DIR`).
Định vị chỉ đọc bản đồ, không ghi gì.

**Bản đồ mẫu `maps/vkist_floor2` không có trên GitHub** vì file quá nặng; nó nằm trong file `RBV1.zip` do nhóm SLAM gửi.
Tải gói từ GitHub thì chép thư mục đó vào `maps/`, hoặc tự vẽ bản đồ bằng `run_mapping.py` trước khi định vị.

## Cài đặt (1 lần)

```bash
# ROS 2 Jazzy desktop đã có sẵn. Cài thêm:
sudo apt update
sudo apt install ros-jazzy-rtabmap-ros ros-jazzy-robot-localization ros-jazzy-nav2-map-server \
                 ros-jazzy-rosbag2-storage-mcap

# FAST-LIO2 (tải mã nguồn, vá, build vào ~/vkist_ws – khoảng 5–10 phút, cần mạng + mật khẩu sudo):
cd RBV1
bash scripts/install_fastlio.sh
```

Nếu bỏ qua bước FAST-LIO2, lần chạy đầu sẽ tự gọi `scripts/install_fastlio.sh`. **Không xoá `~/vkist_ws`.**

## Chạy nhanh

```bash
cd RBV1
python3 run_mapping.py                            # robot: vẽ bản đồ (driver đã bật), Ctrl+C để lưu
python3 run_localization.py                       # robot: định vị trên bản đồ mới nhất (cần có bản đồ trước)
python3 run_mapping.py --bag /duong/dan/bag       # máy tính: vẽ bản đồ từ dữ liệu có sẵn
```

## Tài liệu

| File | Nội dung |
|---|---|
| [docs/GLOSSARY.md](docs/GLOSSARY.md) | giải nghĩa thuật ngữ cho người mới |
| [docs/USAGE.md](docs/USAGE.md) | vẽ bản đồ, định vị, tuỳ chọn dòng lệnh, biến môi trường, kiểm topic |
| [docs/HMI_COMMANDS.md](docs/HMI_COMMANDS.md) | chạy theo lệnh HMI: `/cmd_in`, `/map_name` (tên SLAM), `/selected_map` (bản đồ định vị), phát `/map` |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | pipeline, vai trò từng file, nguồn GitHub / tự viết, topic |
| [docs/CONFIGURATION.md](docs/CONFIGURATION.md) | file cấu hình, lưu ý vận hành, khi có lỗi, giới hạn đã biết |

## Nguồn

[RTAB-Map](https://github.com/introlab/rtabmap_ros) (apt, BSD), [robot_localization](https://github.com/cra-ros-pkg/robot_localization)
(apt, BSD), [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)
(GPL-2.0, có vá), [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) +
[Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) (MIT). Phần còn lại tự viết – chi tiết ở
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
