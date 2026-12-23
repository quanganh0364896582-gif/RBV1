# Bảng thuật ngữ

Dành cho người mới xem dự án, chưa cần biết SLAM. Đọc từ trên xuống là nắm được cách robot tự biết mình ở đâu.

## Ý tưởng chung

| Từ | Nghĩa dễ hiểu |
|---|---|
| **SLAM** | vừa đi vừa vẽ bản đồ, vừa tự xác định vị trí trên bản đồ đang vẽ |
| **Định vị** (localization) | bản đồ đã có sẵn, chỉ xác định robot đang ở đâu trên đó |
| **LiDAR** | cảm biến bắn tia laser quanh mình, đo khoảng cách tới vật xung quanh |
| **IMU** | cảm biến đo gia tốc và tốc độ quay của robot |
| **Đám điểm** (point cloud) | tập điểm 3D mà LiDAR đo được |
| **Lần quét** (scan) | một vòng đo của LiDAR, ở đây khoảng 12 lần mỗi giây |

## Đo đường và sửa sai

| Từ | Nghĩa dễ hiểu |
|---|---|
| **Odometry** (đo đường) | cộng dồn từng đoạn di chuyển nhỏ để biết robot đã đi tới đâu |
| **Trôi** (drift) | sai số nhỏ của odometry cộng dồn, đi càng xa càng lệch |
| **ICP** | cách khớp hai đám điểm chồng khít lên nhau để tính robot đã dịch và quay bao nhiêu |
| **Sửa méo** (deskew) | robot vừa chạy vừa quét nên lần quét bị méo; dùng chuyển động đã biết để nắn lại từng điểm |
| **Keyframe** | lần quét được giữ lại làm mốc của bản đồ, khoảng 1 mốc mỗi giây |
| **Nối vòng** (loop closure) | nhận ra chỗ đã từng đi qua, nhờ đó kéo phần bị trôi về đúng chỗ |
| **EKF** (bộ lọc Kalman mở rộng) | ghép nhiều nguồn đo có sai số thành một vị trí mượt và tin cậy hơn |

## Bản đồ

| Từ | Nghĩa dễ hiểu |
|---|---|
| **Lưới chiếm chỗ** (occupancy grid) | bản đồ 2D chia ô 5 cm, mỗi ô là trống, có vật cản hoặc chưa biết |
| `map.pgm` + `map.yaml` | ảnh bản đồ 2D và thông tin đi kèm (cỡ ô, gốc toạ độ) |
| `rtabmap.db` | dữ liệu đầy đủ của bản đồ (các keyframe, mối nối), cần có để định vị |
| `range_scale` | hệ số nhân khoảng cách LiDAR để bản đồ đúng tỉ lệ thật |

## ROS 2

| Từ | Nghĩa dễ hiểu |
|---|---|
| **Node** | một chương trình nhỏ làm một việc |
| **Topic** | kênh để các node gửi dữ liệu cho nhau, ví dụ `/odom` |
| **Launch** | file khởi động nhiều node cùng lúc |
| **Bag** | file ghi lại dữ liệu cảm biến để phát lại sau này |
| **Driver** | chương trình đọc cảm biến thật rồi phát lên topic (không nằm trong gói này) |
| **QoS** | quy ước gửi/nhận của topic; hai bên không hợp nhau thì không nhận được dữ liệu |
| `ROS_DOMAIN_ID` | số "kênh" chung; các máy phải cùng số mới thấy nhau |

## Khung toạ độ (TF)

TF cho biết vị trí của khung này so với khung kia. Chuỗi khung của gói: `map → camera_init → body → base_link`

| Khung | Là gì |
|---|---|
| `map` | gốc của bản đồ |
| `camera_init` | chỗ FAST-LIO2 bắt đầu đo; RTAB-Map sửa trôi bằng cách chỉnh `map → camera_init` |
| `body` | thân của IMU |
| `base_link` | tâm robot |

## Phần mềm

| Tên | Việc trong gói |
|---|---|
| **FAST-LIO2** | odometry từ LiDAR + IMU, nhanh nhưng trôi dần |
| **RTAB-Map** | nối vòng, dựng bản đồ 2D, định vị trên bản đồ đã lưu |
| **robot_localization** | chạy EKF, phát `/odom` 25 lần/giây |
| **HMI** | màn hình điều khiển robot, gửi lệnh SLAM / STOP / AUTO |
| **Planner** | phần tính đường đi cho robot, dùng `/map` và `/odom` (không nằm trong gói này) |
