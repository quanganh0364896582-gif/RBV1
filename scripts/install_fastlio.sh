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
#  thêm tuỳ chọn ép mặt phẳng mapping.ep_mat_phang (patch_planar_constraint.py, mặc định tắt; yaml: planar_constraint),
#  bản NHẸ 22/10 (patch_lightweight.py): luồng phụ ikd-Tree thức dậy 1 ms thay vì 100 µs + tuỳ chọn publish.vkist_body_xyzi
#  (đám điểm đã sửa méo chỉ x y z intensity cho RTAB-Map)
# =====================================================================
set -e
PATCH_DIR=$(cd "$(dirname "$0")" && pwd)/fastlio_patches   # thư mục chứa 2 bản vá Python
WS=${VKIST_WS:-$HOME/vkist_ws}
SDK2=c0796f04c143; LIVOX_DRV=21445540f0d1; FASTLIO=a4743b095409
SUDO=$([ "$(id -u)" = 0 ] && echo "" || echo sudo)
# In tiêu đề một bước cài đặt
step() { echo; echo "==== $* ===="; }
# Báo lỗi, nhắc gửi chữ in ra cho nhóm SLAM, rồi dừng script
fail()  { echo; echo "ERROR: $*"; echo "-> send all the text printed on screen to the SLAM team"; exit 1; }
trap 'fail "command at line $LINENO failed"' ERR

step "0/6 Checking ROS 2 Jazzy + build tools"
[ -f /opt/ros/jazzy/setup.bash ] || fail "ROS 2 Jazzy is not installed (/opt/ros/jazzy)"
set +u; source /opt/ros/jazzy/setup.bash
REQUIRED_PKGS="git cmake build-essential python3-colcon-common-extensions libpcl-dev libeigen3-dev ros-jazzy-pcl-conversions"
MISSING=$(for p in $REQUIRED_PKGS; do dpkg -s "$p" > /dev/null 2>&1 || printf "%s " "$p"; done)
if [ -n "$MISSING" ]; then
  echo "Installing: $MISSING"
  $SUDO apt-get update && $SUDO apt-get install -y $MISSING
else
  echo "Already installed: $REQUIRED_PKGS"
fi

step "1/6 Livox-SDK2 (library, installed to /usr/local)"
if ls /usr/local/lib/liblivox_lidar_sdk* > /dev/null 2>&1; then
  echo "Already present: $(ls /usr/local/lib/liblivox_lidar_sdk* | tr '\n' ' ') -> skipped"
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

step "2/6 livox_ros_driver2 -> $WS/src"
mkdir -p "$WS/src" && cd "$WS/src"
[ -d livox_ros_driver2 ] || git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2 && git checkout -q $LIVOX_DRV
cp -f package_ROS2.xml package.xml
[ -d launch ] || cp -rf launch_ROS2/ launch/
echo "OK: $(git log -1 --format='%h %s')"

step "3/6 FAST-LIO2 (ROS2 branch) -> $WS/src/FAST_LIO"
cd "$WS/src"
[ -d FAST_LIO ] || git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO && git checkout -q $FASTLIO && git submodule update --init --recursive
echo "OK: $(git log -1 --format='%h %s')"

step "4/6 Four FAST-LIO source changes"
sed -i -e 's/c++14/c++17/g' -e 's/c++0x/c++17/g' -e 's/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/g' CMakeLists.txt
grep -q "17" CMakeLists.txt || fail "could not switch CMakeLists.txt to C++17"
echo "a) C++17: OK"
sed -i 's/create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, imu_cbk)/create_subscription<sensor_msgs::msg::Imu>(imu_topic, 2000, imu_cbk)/' src/laserMapping.cpp
grep -q 'imu_topic, 2000, imu_cbk' src/laserMapping.cpp || fail "could not change the IMU queue in src/laserMapping.cpp"
echo "b) IMU queue 2000: OK"
[ -f "$PATCH_DIR/patch_planar_constraint.py" ] || fail "patch_planar_constraint.py missing in fastlio_patches/"
python3 "$PATCH_DIR/patch_planar_constraint.py" src/laserMapping.cpp
# VKIST_EP_MAT_PHANG / VKIST_NHE: dấu "đã vá" trong mã nguồn (giữ nguyên tên, xem 2 file vá)
grep -q VKIST_EP_MAT_PHANG src/laserMapping.cpp || fail "could not add the planar-constraint option"
echo "c) planar-constraint option (mapping.ep_mat_phang): OK"
[ -f "$PATCH_DIR/patch_lightweight.py" ] || fail "patch_lightweight.py missing in fastlio_patches/"
python3 "$PATCH_DIR/patch_lightweight.py" .
grep -q VKIST_NHE src/laserMapping.cpp && grep -q VKIST_NHE include/ikd-Tree/ikd_Tree.cpp \
  || fail "lightweight patch failed (patch_lightweight.py)"
echo "d) lightweight patch (ikd-Tree 1 ms + publish.vkist_body_xyzi): OK"

step "5/6 Build (a few minutes)"
cd "$WS"
colcon build --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy -DCMAKE_BUILD_TYPE=Release

step "6/6 Check"
source "$WS/install/setup.bash"
ros2 pkg prefix fast_lio > /dev/null || fail "build finished but package fast_lio not found"
trap - ERR
echo "DONE: fast_lio at $(ros2 pkg prefix fast_lio)"
echo "run_mapping.py / run_localization.py source $WS/install/setup.bash automatically – nothing else to do."
echo "Next:  python3 run_mapping.py   or   python3 run_localization.py"
