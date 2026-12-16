# Vẽ bản đồ / định vị theo lệnh HMI (`/cmd_in`, `/map_name`, `/selected_map`)

Bên điều khiển robot (web HMI) phát bản tin lên `/cmd_in`, tên bản đồ MỚI (khi SLAM) lên `/map_name` và bản đồ chọn để ĐỊNH VỊ lên
`/selected_map`; RBV1 **chỉ nghe** 3 topic đó. Danh sách bản đồ: HMI tự đọc thư mục `~/RBV1_output/maps/`.
Sau `STOP` và khi `AUTO`, RBV1 **phát `/map`** (bản đồ đã lưu) để HMI có bản đồ chọn "vị trí hiện tại".

```bash
python3 run_on_command.py --source /home/vistar/projects/ROBOT_HMI/ros2_ws/install/setup.bash
```

## 1. Chạy trên robot với web HMI

Mỗi terminal chạy TRÊN robot, không đặt `ROS_DOMAIN_ID` (HMI dùng mặc định 0):

1. Terminal 1 (rosbridge): `source /opt/ros/jazzy/setup.bash; source /home/vistar/projects/ROBOT_HMI/ros2_ws/install/setup.bash;`
   `ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1 port:=9090`
2. Terminal 2 (web HMI): theo hướng dẫn của bên HMI (`bash tools/run_hmi_lan.sh` trong `~/projects/ROBOT_HMI`).
3. Terminal 3 (xem lệnh): `ros2 topic echo /cmd_in robot_hmi_msgs/msg/CmdIn` (sau khi source 2 file như terminal 1).
4. Terminal 4 (RBV1): driver 2 LiDAR + IMU đã chạy, rồi gõ lệnh ở trên.
5. Trên web: nhập tên bản đồ → nút xanh = `SLAM` (vẽ) → nút dừng = `STOP` (lưu, bản đồ hiện trên web) →
   kéo "vị trí hiện tại" trên bản đồ = `AUTO` (định vị tại chỗ đó, phát `/odom` 25 Hz).

- `--source`: file `setup.bash` của workspace có **gói tin `robot_hmi_msgs`** (kiểu `robot_hmi_msgs/msg/CmdIn`) – cùng
  workspace mà terminal chạy rosbridge đã source. Kiểu bản tin được đọc tự động từ đồ thị ROS; dùng trường
  `mode` và `original_poss`. Nếu terminal đã source sẵn workspace đó thì bỏ qua `--source`.
- Bật driver 2 LiDAR + IMU và bên điều khiển trước, **cùng `ROS_DOMAIN_ID`**.
- Mọi tuỳ chọn khác được chuyển nguyên cho `run_mapping.py` và `run_localization.py` (vd `--no-display`, `--loop off`,
  `--config ...`).

## 2. Bản tin và việc làm

| Bản tin nhận | Việc làm |
|---|---|
| `/map_name` (std_msgs/String) | CHỈ đặt tên cho lệnh `SLAM` **kế tiếp** (1 lần; tên tới chậm ≤ 0,5 s sau lệnh vẫn dùng). `AUTO` không dùng tên này |
| `/selected_map` (std_msgs/String) | bản đồ để ĐỊNH VỊ: tên thư mục trong `~/RBV1_output/maps/`, đường dẫn đầy đủ tới thư mục bản đồ hoặc tới 1 file trong đó (vd `.../test/map.yaml`), hoặc `vkist_floor2` (bản đồ VKIST trong gói). Nhớ cho mọi lệnh `AUTO` sau đó, tới khi chọn lại hoặc `SLAM` mới. Chọn lúc không chạy gì → `/map` đổi ngay sang bản đồ đó. Chọn bản đồ KHÁC lúc đang định vị → tự định vị LẠI trên bản đồ mới (ở chỗ xuất phát của nó; robot ở chỗ khác thì bấm lại "vị trí hiện tại") |
| `mode: SLAM` | vẽ bản đồ (y như `python3 run_mapping.py`): có tên N → `~/RBV1_output/maps/N/` (đã có thì bản cũ đổi tên `N_old_<giờ>`, không xoá); không tên → `maps/<ngày_giờ>/` |
| `mode: STOP` | đang vẽ → lưu `map.pgm/.yaml`, `rtabmap.db`, `start_pose.txt` rồi tắt, sau đó **phát `/map`** bản đồ vừa lưu; đang định vị → tắt định vị |
| `mode: AUTO` | định vị (y như `python3 run_localization.py --map <bản đồ> X Y YAW`): X Y YAW từ `original_poss` (khung map, góc từ quaternion); bản đồ = bản đồ chọn trên `/selected_map`, chưa chọn thì bản đồ vừa vẽ, không nữa thì bản đồ mới nhất; vẫn phát `/map` bản đồ đó |
| `AUTO` lặp với `original_poss` MỚI (lệch > 5 cm / 2°) | gửi `/initialpose` (không khởi động lại định vị) |
| `MANUAL`, mode khác | bỏ qua |

## 3. Quy tắc

- Chỉ phản ứng khi `mode` **đổi**: bên điều khiển phát lặp lại cùng bản tin bao nhiêu lần cũng được.
  `SLAM` khi đang vẽ → bỏ qua; `STOP` khi không chạy gì → bỏ qua; `SLAM`/`AUTO` tới lúc đang lưu → lưu xong mới làm;
  `AUTO` khi đang vẽ → lưu bản đồ rồi định vị trên nó; `SLAM` khi đang định vị → tắt định vị rồi vẽ bản đồ mới.
- `AUTO` không kèm toạ độ → dùng toạ độ gần nhất đã nhận; chưa có thì chỗ xuất phát của bản đồ (`start_pose.txt`).
  Vừa chọn bản đồ mới mà chưa bấm "vị trí hiện tại" trên nó → chỗ xuất phát của bản đồ đó (không dùng toạ độ cũ của bản đồ khác).
- Chọn bản đồ không có → `/map` giữ nguyên, log báo `ERROR` kèm danh sách có sẵn; `AUTO` KHÔNG bật tới khi chọn lại; chọn đúng là tự định vị.
- `SLAM` mới xoá lựa chọn `/selected_map` (AUTO sau lượt vẽ dùng bản đồ vừa vẽ, trừ khi HMI chọn lại).
- Chọn bản đồ lúc đang VẼ → chỉ nhớ, `/map` vẫn là bản đồ đang vẽ.
- `/map` do RBV1 phát: `nav_msgs/OccupancyGrid`, khung `map`, RELIABLE + TRANSIENT_LOCAL, phát lại mỗi khi có bên nghe mới.
  Khi `AUTO`, `/map` của RTAB-Map đổi sang `/_vkist/rtabmap/map` (chỉ 1 bên phát `/map`); khi `SLAM` mới, RBV1 ngừng phát,
  RTAB-Map tự phát `/map` ~1 Hz. `--map-topic ""` = tắt; `--map-every N` = phát lại mỗi N giây.
- Toạ độ chọn trên HMI phải sát chỗ robot đang đứng (≲ 0,5 m, 10°) thì định vị mới tự sửa được.
- HMI phát `STOP` mỗi lần kết nối rosbridge mở lại, khi bấm dừng khẩn và khi huỷ lệnh → đang vẽ thì bản đồ được lưu,
  đang định vị thì tắt định vị.
- Chương trình chạy mãi để chờ lệnh tiếp. Thoát: Ctrl+C trên terminal của nó (đang vẽ thì dừng + lưu như `STOP` rồi mới thoát).
- `--selected-map-topic ""` = không nghe `/selected_map`; `--map-name-topic ""` = không nghe `/map_name`.
- Mỗi lần đổi mode được in ra terminal (kèm giờ).
