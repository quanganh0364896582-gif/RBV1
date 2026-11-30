#!/bin/bash
# =====================================================================
#  CÀI FAST-LIO2 BẰNG 1 LỆNH (Ubuntu 24.04 + ROS 2 Jazzy)   [tự viết]
#    bash scripts/install_fastlio.sh
#  - Build vào thư mục riêng ~/vkist_ws (đổi bằng VKIST_WS=<thư mục>), KHÔNG đụng vào ROS hệ thống.
#  - Hỏi mật khẩu sudo khi cần: cài thư viện còn thiếu (apt) + chép Livox-SDK2 vào /usr/local.
#  - Cần mạng (tải mã nguồn từ GitHub). Khoảng 10–15 phút. Chạy lại nhiều lần không sao (bước đã xong thì bỏ qua).
#  Mã nguồn (ghim đúng phiên bản nhóm SLAM đã thử):
#    FAST-LIO2 nhánh ROS2  a4743b095409  https://github.com/hku-mars/FAST_LIO      (GPL-2.0)
#    livox_ros_driver2     21445540f0d1  https://github.com/Livox-SDK/livox_ros_driver2 (MIT, chỉ cần kiểu tin nhắn)
#    Livox-SDK2            c0796f04c143  https://github.com/Livox-SDK/Livox-SDK2      (MIT)
#  4 chỗ sửa mã nguồn FAST-LIO: C++14 → C++17 (Jazzy cần), hàng đợi IMU 10 → 2000 (IMU HWT905 gửi dồn đợt),
#  thêm tuỳ chọn ép mặt phẳng mapping.ep_mat_phang (patch_planar_constraint.py, mặc định tắt),
#  bản NHẸ 22/10 (patch_lightweight.py): luồng phụ ikd-Tree thức dậy 1 ms thay vì 100 µs + tuỳ chọn publish.vkist_body_xyzi
#  (đám điểm đã sửa méo chỉ x y z intensity cho RTAB-Map)
# =====================================================================
set -e
GOI=$(cd "$(dirname "$0")" && pwd)/fastlio_patches   # thư mục chứa 2 bản vá Python
WS=${VKIST_WS:-$HOME/vkist_ws}
SDK2=c0796f04c143; LIVOX_DRV=21445540f0d1; FASTLIO=a4743b095409
SUDO=$([ "$(id -u)" = 0 ] && echo "" || echo sudo)
# In tiêu đề một bước cài đặt
step() { echo; echo "==== $* ===="; }
# Báo lỗi, nhắc gửi chữ in ra cho nhóm SLAM, rồi dừng script
fail()  { echo; echo "LỖI: $*"; echo "→ gửi toàn bộ chữ in ra màn hình cho nhóm SLAM"; exit 1; }
trap 'fail "lệnh ở dòng $LINENO thất bại"' ERR

step "0/6 Kiểm tra ROS 2 Jazzy + công cụ build"
[ -f /opt/ros/jazzy/setup.bash ] || fail "chưa có ROS 2 Jazzy (/opt/ros/jazzy)"
set +u; source /opt/ros/jazzy/setup.bash
CAN="git cmake build-essential python3-colcon-common-extensions libpcl-dev libeigen3-dev ros-jazzy-pcl-conversions"
THIEU=$(for p in $CAN; do dpkg -s "$p" > /dev/null 2>&1 || printf "%s " "$p"; done)
if [ -n "$THIEU" ]; then
  echo "Cài thêm: $THIEU"
  $SUDO apt-get update && $SUDO apt-get install -y $THIEU
else
  echo "Đã đủ: $CAN"
fi

step "1/6 Livox-SDK2 (thư viện, cài vào /usr/local)"
if ls /usr/local/lib/liblivox_lidar_sdk* > /dev/null 2>&1; then
  echo "Đã có: $(ls /usr/local/lib/liblivox_lidar_sdk* | tr '\n' ' ') → bỏ qua"
else
  TMP=$(mktemp -d)
  git clone https://github.com/Livox-SDK/Livox-SDK2.git "$TMP/Livox-SDK2"
  cd "$TMP/Livox-SDK2" && git checkout -q $SDK2
  mkdir -p build && cd build
  cmake .. -DCMAKE_BUILD_TYPE=Release
  make -j"$(nproc)"
  $SUDO make install
  rm -rf "$TMP"
fi

step "2/6 livox_ros_driver2 → $WS/src"
mkdir -p "$WS/src" && cd "$WS/src"
[ -d livox_ros_driver2 ] || git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2 && git checkout -q $LIVOX_DRV
cp -f package_ROS2.xml package.xml
[ -d launch ] || cp -rf launch_ROS2/ launch/
echo "OK: $(git log -1 --format='%h %s')"

step "3/6 FAST-LIO2 (nhánh ROS2) → $WS/src/FAST_LIO"
cd "$WS/src"
[ -d FAST_LIO ] || git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO && git checkout -q $FASTLIO && git submodule update --init --recursive
echo "OK: $(git log -1 --format='%h %s')"

step "4/6 Bốn chỗ sửa mã nguồn FAST-LIO"
sed -i -e 's/c++14/c++17/g' -e 's/c++0x/c++17/g' -e 's/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/g' CMakeLists.txt
grep -q "17" CMakeLists.txt || fail "chưa đổi được chuẩn C++17 trong CMakeLists.txt"
echo "a) C++17: OK"
sed -i 's/create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, imu_cbk)/create_subscription<sensor_msgs::msg::Imu>(imu_topic, 2000, imu_cbk)/' src/laserMapping.cpp
grep -q 'imu_topic, 2000, imu_cbk' src/laserMapping.cpp || fail "chưa sửa được hàng đợi IMU trong src/laserMapping.cpp"
echo "b) hàng đợi IMU 2000: OK"
[ -f "$GOI/patch_planar_constraint.py" ] || fail "thiếu patch_planar_constraint.py trong fastlio_patches/"
python3 "$GOI/patch_planar_constraint.py" src/laserMapping.cpp
grep -q VKIST_EP_MAT_PHANG src/laserMapping.cpp || fail "chưa thêm được tuỳ chọn ép mặt phẳng"
echo "c) tuỳ chọn ép mặt phẳng (mapping.ep_mat_phang): OK"
[ -f "$GOI/patch_lightweight.py" ] || fail "thiếu patch_lightweight.py trong fastlio_patches/"
python3 "$GOI/patch_lightweight.py" .
grep -q VKIST_NHE src/laserMapping.cpp && grep -q VKIST_NHE include/ikd-Tree/ikd_Tree.cpp \
  || fail "chưa vá nhẹ được (patch_lightweight.py)"
echo "d) bản nhẹ 22/10 (ikd-Tree 1 ms + publish.vkist_body_xyzi): OK"

step "5/6 Build (vài phút)"
cd "$WS"
colcon build --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy -DCMAKE_BUILD_TYPE=Release

step "6/6 Kiểm tra"
source "$WS/install/setup.bash"
ros2 pkg prefix fast_lio > /dev/null || fail "build xong nhưng không thấy gói fast_lio"
trap - ERR
echo "XONG: fast_lio ở $(ros2 pkg prefix fast_lio)"
echo "run_mapping.py / run_localization.py tự nạp $WS/install/setup.bash – không phải làm gì thêm."
echo "Bước tiếp:  python3 run_mapping.py   hoặc   python3 run_localization.py"
