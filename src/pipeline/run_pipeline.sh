#!/usr/bin/env bash
# =====================================================================
#  RBV1 PIPELINE RUNNER – khởi động, theo dõi và dừng an toàn pipeline FAST-LIO2 + RTAB-Map   [tự viết]
# =====================================================================
#  Thường KHÔNG gọi trực tiếp: run_mapping.py / run_localization.py (src/pipeline/launcher.py) chuẩn bị biến môi trường rồi gọi
#     bash run_pipeline.sh mapping
#     bash run_pipeline.sh localization [X Y YAW_ĐỘ]
#  Việc làm theo thứ tự:
#     1. (chạy bag) tự chuyển cấu hình sang chế độ bag
#     2. ros2 launch launch/slam_localization.launch.py (FAST-LIO2 + RTAB-Map + EKF /odom + các node của gói)
#     3. ghim FAST-LIO2 + RTAB-Map vào nhân CPU nhanh
#     4. mở cửa sổ bản đồ (src/nodes/map_viewer.py) hoặc RViz
#     5. định vị: gửi vị trí ban đầu /initialpose
#     6. Ctrl+C: (vẽ bản đồ) lưu map.pgm/.yaml → tắt các node (RTAB-Map đóng rtabmap.db) → start_pose.txt
#        + optimized_trajectory.txt
#  Biến môi trường:
#     CONFIG       file cấu hình (bắt buộc)
#     MAP_DIR      thư mục bản đồ: rtabmap.db, map.pgm/.yaml, start_pose.txt, range_scale.txt (vẽ: ghi vào; định vị: chỉ đọc)
#     RUN_LOG      file nhận đầu ra của các node (mặc định /tmp/rbv1_<chế độ>.log, ghi đè mỗi lượt)
#     BAG          chạy data có sẵn: phát bag thay cho cảm biến thật; phát xong tự lưu và dừng
#     BAG_RATE     tốc độ phát bag (vd 0.5);  BAG_TOPICS  chỉ phát các topic này
#     AUTO_STATIC_TF  (khi BAG) 1 = tự phát vị trí lắp cảm biến từ cấu hình, bỏ /tf_static + /tf của bag;
#                  0 = dùng /tf_static trong bag; auto (mặc định) = 1 với cấu hình có mục lidar1
#     LOOP=on|off  ghi đè loop_closure.enabled
#     VIEWER=none|window|rviz   VIEW_ROTATE=<độ>   VIEW_FULLSCREEN=true   SHOW_TRAJECTORY=0
#     PIN_CORES=0  không ghim nhân;  FAST_CORES="0-11"  chỉ định tay các nhân được dùng
#     LOCALIZATION_HINT  lệnh định vị in ra sau khi vẽ xong
#     VKIST_WS     workspace chứa FAST-LIO2 (mặc định ~/vkist_ws)
# =====================================================================
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
PKG=$(cd "$HERE/../.." && pwd)   # thư mục RBV1/
MODE=$1
CFG=${CONFIG:?"CONFIG (configuration file) is not set – run via run_mapping.py / run_localization.py"}
MAP_DIR=${MAP_DIR:?"MAP_DIR (map folder) is not set"}

if [ -z "$ROS_DISTRO" ]; then
  for f in /opt/ros/*/setup.bash; do source "$f"; break; done
fi
WS=${VKIST_WS:-$HOME/vkist_ws}
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
command -v ros2 > /dev/null || { echo "ERROR: ROS 2 is not installed (ros2 command not found)"; exit 1; }

case "$MODE" in
  mapping)      LOC=false ;;
  localization) LOC=true
                [ -f "$MAP_DIR/rtabmap.db" ] || { echo "ERROR: no map $MAP_DIR/rtabmap.db – build a map first"; exit 1; } ;;
  *) echo "Usage:  bash $0 mapping   |   bash $0 localization [X Y YAW_DEG]"; exit 1 ;;
esac
mkdir -p "$MAP_DIR"
LOG=${RUN_LOG:-/tmp/rbv1_$MODE.log}

# ---- 1a. Chạy bag (BAG=...): tự chuyển cấu hình sang chế độ bag, không phải sửa yaml ----
#   - run.source: bag (đồng hồ /clock của bag)
#   - AUTO_STATIC_TF=1: tự phát vị trí lắp cảm biến từ cấu hình (góc LiDAR sau đã hiệu chỉnh), bỏ /tf_static, /tf của bag;
#     chỉ phát 2 LiDAR + IMU (ảnh camera trong bag không phát)
if [ -n "$BAG" ]; then
  CFG_BAG=$(mktemp --suffix=.yaml)
  trap 'rm -f "$CFG_BAG"' EXIT
  TOPICS_BAG=$(python3 - "$CFG" "$CFG_BAG" "$BAG" "${AUTO_STATIC_TF:-auto}" <<'PY'
import os, sys, yaml
cfg_in, cfg_out, bag, auto_tf = sys.argv[1:5]
c = yaml.safe_load(open(cfg_in, encoding='utf-8'))
meta = os.path.join(bag if os.path.isdir(bag) else os.path.dirname(bag), 'metadata.yaml')
have = set()
if os.path.exists(meta):
    m = yaml.safe_load(open(meta, encoding='utf-8'))['rosbag2_bagfile_information']
    have = {t['topic_metadata']['name'] for t in m['topics_with_message_count']}
c.setdefault('run', {})['source'] = 'bag'
if auto_tf == 'auto':
    auto_tf = '1' if isinstance(c.get('lidar1'), dict) else '0'
note = lambda s: print('   [bag] ' + s, file=sys.stderr)
if auto_tf == '1':
    c.setdefault('frames', {})['publish_static_tf'] = True
    note('sensor mounting poses published from the configuration file; /tf_static + /tf of the bag ignored')
yaml.safe_dump(c, open(cfg_out, 'w', encoding='utf-8'), allow_unicode=True, sort_keys=False)
if auto_tf == '1':
    # chỉ phát topic cảm biến gói dùng (LiDAR trước, LiDAR sau nếu bật, IMU); bag có ảnh camera thì bỏ, đỡ tải máy
    l2 = c.get('lidar2') or {}
    want = {(c.get('lidar1') or {}).get('topic'), (c.get('topics') or {}).get('imu'),
            l2.get('topic') if l2.get('enabled') else None} - {None}
    play = sorted(have & want) if have & want else sorted(have - {'/tf_static', '/tf'})
    print('AUTO_TF ' + ' '.join(play))
PY
) || exit 1
  CFG="$CFG_BAG"
  if [ "${TOPICS_BAG%% *}" = AUTO_TF ]; then
    # vị trí lắp do launch phát → không phát /tf_static, /tf của bag (tránh 2 nguồn khác nhau)
    [ -z "$BAG_TOPICS" ] && BAG_TOPICS="${TOPICS_BAG#AUTO_TF}"
    BAG_TOPICS=$(for t in $BAG_TOPICS; do [ "$t" != /tf_static ] && [ "$t" != /tf ] && printf "%s " "$t"; done)
  fi
fi

echo "== Start: $MODE  (config: $CFG)${LOOP:+  loop closure: $LOOP}"

# ---- 2. Khởi động các node ROS 2 ----
# setsid: tách nhóm tiến trình riêng, để Ctrl+C chỉ báo cho script này (lưu bản đồ trước rồi mới tắt RTAB-Map)
# Hệ số hiệu chỉnh cự ly 2 LiDAR (range_scale): vẽ bản đồ theo file cấu hình rồi LƯU vào range_scale.txt của bản đồ;
# định vị dùng đúng hệ số đã lưu cùng bản đồ (bản đồ cũ không có file = 1.0) để lần quét khớp cùng tỉ lệ với bản đồ.
RS_ARGS=""
if [ "$MODE" = localization ]; then
  RSF=1.0; RSR=1.0
  [ -f "$MAP_DIR/range_scale.txt" ] && read -r RSF RSR < "$MAP_DIR/range_scale.txt"
  RSF=${RSF:-1.0}; RSR=${RSR:-$RSF}
  RS_ARGS="range_scale_front:=$RSF range_scale_rear:=$RSR"
  echo "   Range scale from the map: front LiDAR $RSF, rear LiDAR $RSR"
fi
setsid ros2 launch "$PKG/launch/slam_localization.launch.py" config:="$CFG" localization:=$LOC \
  database:="$MAP_DIR/rtabmap.db" ${LOOP:+loop:=$LOOP} $RS_ARGS > "$LOG" 2>&1 &
LPID=$!

# ---- 3. Ghim nhân CPU nhanh ----
#   Máy robot (Intel lai): CPU 0–3 nhân P 4,3 GHz, 4–11 nhân E 3,6 GHz, 12–13 nhân tiết kiệm 2,1 GHz. FAST-LIO2 rơi vào
#   nhân tiết kiệm thì không kịp 12 lần quét/giây → ghim fastlio_mapping + rtabmap (mọi luồng) vào các nhân có xung tối đa
#   ≥ 70 % nhân nhanh nhất (robot: CPU 0–11). Máy các nhân như nhau / không đọc được xung → không ghim.
if [ "${PIN_CORES:-1}" != 0 ]; then
  [ -z "$FAST_CORES" ] && FAST_CORES=$(lscpu -e=CPU,MAXMHZ 2>/dev/null | python3 -c "
import sys
r = [l.split() for l in sys.stdin.read().splitlines()[1:]]
r = [(int(a[0]), float(a[1].replace(',', '.'))) for a in r if len(a) == 2 and a[1].replace(',', '').replace('.', '').isdigit()]
if r:
    top = max(m for _, m in r)
    fast = [c for c, m in r if m >= 0.70 * top]
    if len(fast) < len(r) and len(fast) >= 2:
        print(','.join(map(str, fast)))" 2>/dev/null)
  if [ -n "$FAST_CORES" ]; then
    echo "   Pinning FAST-LIO2 + RTAB-Map to fast cores: CPU $FAST_CORES (--no-pin-cores to disable)"
    ( set +e; pinned=" "; for i in $(seq 120); do      # chờ 2 chương trình hiện ra rồi ghim mọi luồng
        for name in lib/fast_lio/fastlio_mapping lib/rtabmap_slam/rtabmap; do
          for pid in $(pgrep -f "$name"); do
            case "$pinned" in *" $pid "*) continue ;; esac
            taskset -a -cp "$FAST_CORES" "$pid" > /dev/null 2>&1 && pinned="$pinned$pid "
          done
        done
        [ $(echo $pinned | wc -w) -ge 2 ] && break
        sleep 1
      done ) &
  fi
fi

# Ctrl+C khi đang khởi động: tắt luôn cả nhóm node (không để RTAB-Map, FAST-LIO2 chạy mồ côi)
trap 'echo; echo "   Stopped during start-up -> shutting down the nodes (no map to save yet)"; kill -INT -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$LPID 2>/dev/null; exit 130' INT
printf "   Starting RTAB-Map + FAST-LIO2"
until ros2 service list 2>/dev/null | grep -q '^/rtabmap/publish_map$'; do
  kill -0 $LPID 2>/dev/null || { echo; echo "ERROR: the pipeline stopped unexpectedly, see $LOG"; exit 1; }
  printf "."; sleep 1
done
echo " ready."
STOP=""
trap 'STOP=1' INT   # từ đây Ctrl+C = "dừng và lưu"

# ---- 4. Màn hình xem bản đồ ----
VPID=""
if [ "${VIEWER:-none}" != none ] && [ -z "$DISPLAY" ] && [ -z "$WAYLAND_DISPLAY" ]; then
  echo "   No screen on this machine (DISPLAY empty) -> map window not opened"
elif [ "${VIEWER:-none}" = rviz ]; then
  if ! command -v rviz2 > /dev/null; then
    echo "   rviz2 not installed (sudo apt install ros-$ROS_DISTRO-rviz2) -> RViz not opened"
  else
    # chạy bag: đồng hồ /clock của bag (use_sim_time); cảm biến thật: đồng hồ máy
    setsid rviz2 -d "$PKG/configs/rviz/map_view.rviz" --ros-args -p use_sim_time:=$([ -n "$BAG" ] && echo true || echo false) \
      > /dev/null 2>&1 &
    VPID=$!
    echo "   RViz opened. Closing it does not affect the pipeline."
  fi
elif [ "${VIEWER:-none}" = window ]; then
  if ! python3 -c "import python_qt_binding.QtWidgets" 2> /dev/null && ! python3 -c "import PyQt5.QtWidgets" 2> /dev/null; then
    echo "   Qt for Python is missing (part of ros-$ROS_DISTRO-desktop) -> map window not opened"
  else
    setsid python3 "$PKG/src/nodes/map_viewer.py" --ros-args -p rotation_deg:=${VIEW_ROTATE:-0} \
      -p fullscreen:=${VIEW_FULLSCREEN:-false} -p show_trajectory:=$([ "${SHOW_TRAJECTORY:-1}" = 0 ] && echo false || echo true) \
      > /dev/null 2>&1 &
    VPID=$!
    echo "   Map window opened. Closing it does not affect the pipeline."
  fi
fi

# ---- 5. Định vị: vị trí ban đầu ----
if [ "$MODE" = localization ] && [ -z "$2" ]; then
  # không ghi X Y YAW → robot đặt ở đúng chỗ xuất phát lúc vẽ bản đồ (start_pose.txt; bản đồ gói cũ: vi_tri_xuat_phat.txt)
  for f in "$MAP_DIR/start_pose.txt" "$MAP_DIR/vi_tri_xuat_phat.txt"; do   # vi_tri_xuat_phat.txt: tên file của gói cũ
    if [ -f "$f" ]; then
      set -- "$1" $(cat "$f")
      echo "   No pose given -> using the start pose of the map ($f)"
      break
    fi
  done
fi
if [ "$MODE" = localization ] && [ -n "$2" ]; then
  Q=$(python3 -c "import math,sys; a=math.radians(float(sys.argv[1])); print('%.6f %.6f' % (math.sin(a/2), math.cos(a/2)))" "$4")
  set -- "$@" $Q
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: $2, y: $3, z: 0.0}, orientation: {z: $5, w: $6}}}}" > /dev/null
  echo "   Initial pose set: x=$2 m, y=$3 m, yaw=$4°"
fi

# ---- Chạy: phát bag, hoặc chờ Ctrl+C khi chạy cảm biến thật ----
if [ -n "$BAG" ]; then
  echo "   Playing data from $BAG ..."
  # "|| true": Ctrl+C làm bag play trả mã lỗi; với set -e script sẽ thoát ngang, bỏ node chạy mồ côi
  [ -z "$STOP" ] && { ros2 bag play "$BAG" --clock ${BAG_RATE:+--rate $BAG_RATE} ${BAG_TOPICS:+--topics $BAG_TOPICS} \
    < /dev/null > /dev/null 2>&1 || true; }
  [ -z "$STOP" ] && sleep 3
else
  echo "   RUNNING. Drive the robot. When finished press Ctrl+C (once, then wait for the DONE line)."
  set +e   # Ctrl+C làm lệnh sleep trả mã lỗi; không được để script thoát trước khi lưu bản đồ
  while [ -z "$STOP" ] && kill -0 $LPID 2>/dev/null; do sleep 1; done
  echo
fi
set +e
trap '' INT   # từ đây bỏ qua Ctrl+C thêm, để lưu bản đồ và tắt cho trọn vẹn

[ -n "$STOP" ] && echo "   Ctrl+C received. Do NOT press again: saving and shutting down (usually 10–20 s)..."

# ---- 6a. Vẽ bản đồ: lưu bản đồ 2D ----
if [ "$MODE" = mapping ]; then
  echo "   Saving the map..."
  # RTAB-Map chỉ phát /map khi có chương trình đang nghe → bật map_saver chờ trước rồi nhờ RTAB-Map phát lại.
  # --free 0.196: ô chưa khám phá lưu thành điểm ảnh 205; với 0.25, Nav2 map_server sẽ coi ô chưa khám phá là trống.
  ( cd "$MAP_DIR" && ros2 run nav2_map_server map_saver_cli -t /map -f map --fmt pgm --occ 0.65 --free 0.196 \
      --ros-args -p save_map_timeout:=30.0 >> "$LOG" 2>&1 ) &
  MS=$!
  sleep 3
  if ! timeout 60 ros2 service call /rtabmap/publish_map rtabmap_msgs/srv/PublishMap \
      "{global_map: true, optimized: true, graph_only: false}" > /dev/null 2>&1; then
    echo "   ERROR: RTAB-Map did not answer within 60 s (hung). Run again; log: $LOG"
  fi
  wait $MS && echo "   Saved: $MAP_DIR/map.pgm, $MAP_DIR/map.yaml" || echo "   ERROR saving the map, see $LOG"
fi

# ---- 6b. Tắt các node ----
echo "   Shutting down RTAB-Map (saving rtabmap.db)..."
# SIGINT cho CẢ NHÓM (như Ctrl+C): từng node tự tắt êm, RTAB-Map đóng database đúng cách.
kill -INT -- -$LPID 2>/dev/null || true
# Chờ RTAB-Map + FAST-LIO2 tự tắt (không chờ "ros2 launch": chạy nền nên bỏ qua SIGINT, không tự thoát)
for i in $(seq 60); do
  pgrep -g $LPID -f 'rtabmap_slam/rtabmap|fastlio_mapping' > /dev/null 2>&1 || break
  sleep 1
done
pgrep -g $LPID -f 'rtabmap_slam/rtabmap' > /dev/null 2>&1 && \
  echo "   RTAB-Map did not stop within 60 s -> killed (rtabmap.db may miss the last part)"
kill -TERM -- -$LPID 2>/dev/null || true
sleep 1
kill -KILL -- -$LPID 2>/dev/null || true
wait $LPID 2>/dev/null || true
[ -n "$VPID" ] && kill -TERM -- -$VPID 2>/dev/null

if [ "$MODE" = localization ]; then
  N=$(grep -c "rtabmap (" "$LOG" || true)
  echo "== DONE localization. RTAB-Map updated the pose $N times."
  exit 0
fi

# ---- 6c. Vẽ bản đồ: chỗ xuất phát + quỹ đạo đã tối ưu ----
chmod -R a+rwX "$MAP_DIR" 2>/dev/null || true
# Chỗ xuất phát (vị trí + hướng robot lúc bắt đầu vẽ, trên bản đồ) để lần sau định vị. Hướng KHÔNG nhất thiết là 0°.
TMPD=$(mktemp -d)
rtabmap-export --poses --poses_format 10 --output_dir "$TMPD" --output start "$MAP_DIR/rtabmap.db" > /dev/null 2>&1
POSES="$TMPD/start_poses.txt"
START_POSE=$(grep -v '^#' "$POSES" 2>/dev/null | head -1 | python3 -c "
import sys, math
v = sys.stdin.read().split()
if len(v) >= 8:
    qx, qy, qz, qw = map(float, v[4:8])
    print('%.3f %.3f %.1f' % (float(v[1]), float(v[2]), math.degrees(math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz)))))")
# Robot chưa di chuyển → bản đồ chỉ có 1 nút, rtabmap-export báo "no odometry poses" → đọc nút đầu trong database
[ -n "$START_POSE" ] || START_POSE=$(python3 -c "
import sqlite3, struct, sys, math
r = sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True).execute('SELECT pose FROM Node ORDER BY id LIMIT 1').fetchone()
if r:
    m = struct.unpack('12f', r[0])
    print('%.3f %.3f %.1f' % (m[3], m[7], math.degrees(math.atan2(m[4], m[0]))))" "$MAP_DIR/rtabmap.db" 2>/dev/null)
if [ -n "$START_POSE" ]; then
  echo "$START_POSE" > "$MAP_DIR/start_pose.txt"
  chmod a+rw "$MAP_DIR/start_pose.txt" 2>/dev/null || true
  echo "   Start pose on the map (x y yaw°): $START_POSE  -> start_pose.txt"
  echo "   Next time place the robot EXACTLY here, then run:  ${LOCALIZATION_HINT:-CONFIG=$CONFIG MAP_DIR=$MAP_DIR bash run_pipeline.sh localization}"
fi
# Hệ số hiệu chỉnh cự ly đã dùng khi vẽ → định vị trên bản đồ này dùng lại đúng hệ số đó
python3 -c "
import sys, yaml
c = yaml.safe_load(open(sys.argv[1], encoding='utf-8')) or {}
print(float((c.get('lidar1') or {}).get('range_scale', 1.0)), float((c.get('lidar2') or {}).get('range_scale', 1.0)))" "$CFG" \
  > "$MAP_DIR/range_scale.txt" 2>/dev/null && chmod a+rw "$MAP_DIR/range_scale.txt" 2>/dev/null || true
# Quỹ đạo robot sau nối vòng (định dạng TUM: giờ x y z qx qy qz qw) = vị trí robot trong lúc vẽ bản đồ
if [ -s "$POSES" ]; then
  cp "$POSES" "$MAP_DIR/optimized_trajectory.txt"
  chmod a+rw "$MAP_DIR/optimized_trajectory.txt" 2>/dev/null || true
fi
rm -rf "$TMPD"
echo "== DONE. Map saved in: $MAP_DIR"
