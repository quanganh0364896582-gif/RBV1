#!/usr/bin/env python3
"""
RBV1 PIPELINE LAUNCHER – phần chung của run_mapping.py và run_localization.py   [tự viết]

Chuẩn bị mọi thứ rồi gọi src/pipeline/run_pipeline.sh:
  1. Đọc tuỳ chọn dòng lệnh, file cấu hình (mặc định configs/unitree_l2_dual_lidar.yaml).
  2. Kiểm gói ROS 2 bắt buộc (rtabmap, robot_localization, nav2_map_server) và FAST-LIO2 trong workspace ~/vkist_ws (đổi bằng VKIST_WS): thiếu hoặc thiếu bản vá → tự chạy install_fastlio.sh.
  3. Chọn thư mục bản đồ (gốc đổi bằng OUTPUT_DIR, mặc định ~/RBV1_output):
       vẽ bản đồ : maps/<ngày_giờ>/  rtabmap.db, map.pgm/.yaml, start_pose.txt, range_scale.txt, optimized_trajectory.txt
       định vị   : chỉ ĐỌC thư mục bản đồ (không ghi gì)
  4. Cảm biến thật: chờ driver phát DỮ LIỆU 2 LiDAR + IMU.  Data có sẵn (--bag): tìm thư mục bag, ROS_DOMAIN_ID riêng.
  5. Chạy run_pipeline.sh. Ctrl+C trên terminal đi thẳng vào run_pipeline.sh (dừng + lưu an toàn); lớp này chờ nó xong.
"""
import argparse
import datetime
import glob
import os
import signal
import subprocess
import sys
import time

import yaml

PKG_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # thư mục RBV1/
PIPELINE_SCRIPT = os.path.join(PKG_DIR, 'src', 'pipeline', 'run_pipeline.sh')
INSTALL_SCRIPT = os.path.join(PKG_DIR, 'scripts', 'install_fastlio.sh')
DEFAULT_CONFIG = os.path.join(PKG_DIR, 'configs', 'unitree_l2_dual_lidar.yaml')
BUNDLED_MAPS = {'vkist_floor2': os.path.join(PKG_DIR, 'maps', 'vkist_floor2')}   # bản đồ có sẵn trong gói
BUNDLED_ROTATION = {'vkist_floor2': -18.0}      # xoay hiển thị cho toà nằm ngang trên màn hình (độ)
OUTPUT_ROOT = os.path.expanduser(os.environ.get('OUTPUT_DIR', '~/RBV1_output'))
FASTLIO_WS = os.path.expanduser(os.environ.get('VKIST_WS', '~/vkist_ws'))
BAG_DOMAIN_ID = '77'      # chạy bag: tách khỏi robot / máy khác cùng mạng
START_POSE_FILES = ('start_pose.txt', 'vi_tri_xuat_phat.txt')   # tên mới / tên của bản đồ vẽ bằng gói cũ


def fail(msg):
    """In "LỖI: ..." rồi thoát mã 1."""
    print('LỖI: ' + msg, flush=True)
    sys.exit(1)


def load_yaml(path):
    """Đọc file yaml (UTF-8); file rỗng → {}."""
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


# ------------------------------------------------------------------ dữ liệu bag
def find_bag(path):
    """Trả về thư mục bag ROS 2 (có metadata.yaml). Nhận: thư mục bag, file .mcap/.db3, hoặc thư mục chứa đúng 1 bag."""
    p = os.path.abspath(os.path.expanduser(path))
    if os.path.isfile(p):
        if p.endswith(('.mcap', '.db3')):
            return os.path.dirname(p)
        fail('%s không phải file bag (.mcap/.db3)' % p)
    if not os.path.isdir(p):
        fail('không thấy %s' % p)
    if os.path.exists(os.path.join(p, 'metadata.yaml')):
        return p
    found, depth0 = [], p.rstrip(os.sep).count(os.sep)
    for d, ds, fs in os.walk(p):
        if d.count(os.sep) - depth0 >= 3:
            ds[:] = []
        if 'metadata.yaml' in fs:
            found.append(d)
            ds[:] = []
    if len(found) == 1:
        print('   Tìm thấy bag: ' + found[0])
        return found[0]
    if not found:
        fail('trong %s không có bag ROS 2 (thư mục chứa metadata.yaml)' % p)
    fail('trong %s có %d bag, hãy chỉ rõ 1 cái:\n   ' % (p, len(found)) + '\n   '.join(sorted(found)))


# ------------------------------------------------------------------ FAST-LIO2
def fastlio_enabled(cfg):
    """Cấu hình có bật FAST-LIO2 (lio.enabled) không."""
    return str((cfg.get('lio') or {}).get('enabled', False)).lower() == 'true'


def fastlio_installed():
    """Máy đã có FAST-LIO2 (trong VKIST_WS hoặc /opt/ros) chưa."""
    if os.path.isdir(os.path.join(FASTLIO_WS, 'install', 'fast_lio')):
        return True
    return bool(glob.glob('/opt/ros/*/share/fast_lio'))


def fastlio_missing_patches(cfg, skip_lightweight=False):
    """Lý do (chuỗi) nếu file chạy fastlio_mapping thiếu bản vá mà cấu hình cần, không thì ''.
    Nhận ra bản vá bằng tên tham số có trong file chạy:
      mapping.ep_mat_phang     ← scripts/fastlio_patches/patch_planar_constraint.py (thiếu: tham số bị bỏ qua → trôi độ cao)
      publish.vkist_body_xyzi  ← scripts/fastlio_patches/patch_lightweight.py (thiếu: launch tự dùng cách cũ, nặng hơn)"""
    lio = cfg.get('lio') or {}
    lio_lite = (cfg.get('dinh_vi_nhe') or {}).get('lio') or {}
    need = []
    if str(((lio.get('fastlio') or {}).get('mapping') or {}).get('ep_mat_phang', False)).lower() == 'true':
        need.append((b'ep_mat_phang', 'chưa có bản vá ép mặt phẳng'))
    if not skip_lightweight and \
            str(lio.get('may_diem_fastlio', lio_lite.get('may_diem_fastlio', False))).lower() == 'true':
        need.append((b'vkist_body_xyzi', 'chưa có bản vá nhẹ'))
    if not need:
        return ''
    for b in [os.path.join(FASTLIO_WS, 'install', 'fast_lio', 'lib', 'fast_lio', 'fastlio_mapping')] + \
            glob.glob('/opt/ros/*/lib/fast_lio/fastlio_mapping'):
        if os.path.isfile(b):
            with open(b, 'rb') as f:
                content = f.read()
            return ', '.join(reason for mark, reason in need if mark not in content)
    return ''


def ensure_fastlio(cfg):
    """Thiếu FAST-LIO2 hoặc thiếu bản vá mà cấu hình cần → tự chạy install_fastlio.sh; cài hỏng thì dừng."""
    if not fastlio_enabled(cfg) or (fastlio_installed() and not fastlio_missing_patches(cfg)):
        return
    reason = 'máy chưa có FAST-LIO2' if not fastlio_installed() else 'FAST-LIO2 là bản cũ, ' + fastlio_missing_patches(cfg)
    print('== %s → TỰ CÀI bằng install_fastlio.sh (cần mạng + mật khẩu sudo, khoảng 3–10 phút)...' % reason, flush=True)
    subprocess.call(['bash', INSTALL_SCRIPT], cwd=PKG_DIR)
    if not fastlio_installed() or fastlio_missing_patches(cfg, skip_lightweight=True):
        fail('cài FAST-LIO2 không thành công – xem thông báo phía trên')
    if fastlio_missing_patches(cfg):
        print('== CHÚ Ý: chưa có bản vá nhẹ → vẫn chạy, nhưng nặng hơn.', flush=True)


def check_ros_packages():
    """Dừng sớm, báo rõ lệnh apt, nếu thiếu gói ROS 2 bắt buộc (RTAB-Map, robot_localization, map_saver)."""
    need = {'rtabmap_slam': 'ros-jazzy-rtabmap-ros', 'robot_localization': 'ros-jazzy-robot-localization',
            'nav2_map_server': 'ros-jazzy-nav2-map-server'}
    missing = [apt for pkg, apt in need.items() if not glob.glob('/opt/ros/*/share/%s' % pkg)]
    if missing:
        fail('thiếu gói ROS 2 → sudo apt install ' + ' '.join(missing))


# ------------------------------------------------------------------ driver cảm biến
def sensor_topics(cfg):
    """Topic driver phải phát: LiDAR trước, LiDAR sau (nếu bật), IMU."""
    t = [(cfg.get('lidar1') or {}).get('topic') or (cfg.get('topics') or {}).get('lidar')]
    l2 = cfg.get('lidar2') or {}
    if str(l2.get('enabled', False)).lower() == 'true':
        t.append(l2.get('topic'))
    t.append((cfg.get('topics') or {}).get('imu'))
    return [x for x in t if x]


def _ros_bash(cmd):
    """Chạy 1 lệnh bash đã nạp môi trường ROS 2, trả về kết quả (stdout, stderr)."""
    ros = sorted(glob.glob('/opt/ros/*/setup.bash'))
    return subprocess.run(['bash', '-c', ('source %s > /dev/null 2>&1; ' % ros[0] if ros else '') + cmd],
                          capture_output=True, text=True)


def list_topics():
    """Tập topic đang có (ros2 topic list, chờ tối đa 15 s)."""
    return set(_ros_bash('timeout 15 ros2 topic list').stdout.split())


def has_data(topic):
    """Topic có gói dữ liệu thật không (nhận được 1 gói trong 8 s)."""
    return 'sec' in _ros_bash('timeout 8 ros2 topic echo %s --once --field header.stamp' % topic).stdout


def wait_for_driver(cfg):
    """Chờ tới khi mọi topic cảm biến cần thiết có DỮ LIỆU; báo mỗi 15 s; Ctrl+C để thoát."""
    need = sensor_topics(cfg)
    print('== CHỜ DRIVER: %s  (ROS_DOMAIN_ID=%s)' % (' '.join(need), os.environ.get('ROS_DOMAIN_ID', '0')), flush=True)
    t0, last = time.time(), -1e9
    try:
        while True:
            have = list_topics()
            missing = [t for t in need if t not in have]
            silent = [] if missing else [t for t in need if not has_data(t)]
            if not missing and not silent:
                print('   Đã nhận dữ liệu: ' + ' '.join(need), flush=True)
                return
            if time.time() - last > 15:
                if missing:
                    print('   Chưa thấy topic %s → bật driver 2 LiDAR + IMU (cùng ROS_DOMAIN_ID). Đã chờ %.0f s, '
                          'Ctrl+C để thoát...' % (' '.join(missing), time.time() - t0), flush=True)
                else:
                    print('   Topic %s CÓ TÊN nhưng KHÔNG có dữ liệu (driver chưa chạy / đã tắt). Đã chờ %.0f s...'
                          % (' '.join(silent), time.time() - t0), flush=True)
                last = time.time()
            time.sleep(2)
    except KeyboardInterrupt:
        print()
        sys.exit(130)


# ------------------------------------------------------------------ bản đồ
def latest_map():
    """Thư mục bản đồ mới nhất (có rtabmap.db) trong OUTPUT_ROOT/maps; chưa có → None."""
    d = os.path.join(OUTPUT_ROOT, 'maps')
    cand = [os.path.join(d, x) for x in os.listdir(d)] if os.path.isdir(d) else []
    cand = [x for x in cand if os.path.isfile(os.path.join(x, 'rtabmap.db'))]
    return max(cand, key=os.path.getmtime) if cand else None


def read_start_pose(map_dir):
    """Đọc chỗ xuất phát "x y góc_độ" của bản đồ (start_pose.txt; bản đồ cũ: vi_tri_xuat_phat.txt)."""
    for name in START_POSE_FILES:
        p = os.path.join(map_dir, name)
        if os.path.isfile(p):
            return open(p).read().strip()
    return None


# ------------------------------------------------------------------ chạy
def run_pipeline(cmd, env):
    """Chạy run_pipeline.sh. Ctrl+C trên terminal tới cả nhóm tiến trình: lớp này bỏ qua, run_pipeline.sh xử lý."""
    previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        p = subprocess.Popen(cmd, cwd=os.path.dirname(PIPELINE_SCRIPT), env=env,
                             preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        while True:
            try:
                return p.wait()
            except KeyboardInterrupt:
                pass
    finally:
        signal.signal(signal.SIGINT, previous)


def build_parser(mode):
    """Tạo bộ đọc tuỳ chọn dòng lệnh cho run_mapping.py / run_localization.py."""
    prog = 'python3 run_mapping.py' if mode == 'mapping' else 'python3 run_localization.py'
    desc = ('VẼ BẢN ĐỒ (SLAM) bằng FAST-LIO2 + RTAB-Map. Ctrl+C MỘT lần để dừng và lưu bản đồ.' if mode == 'mapping'
            else 'ĐỊNH VỊ trên bản đồ đã vẽ (FAST-LIO2 + RTAB-Map + EKF). Phát /odom 25 Hz + /map. Ctrl+C MỘT lần để dừng.')
    ap = argparse.ArgumentParser(prog=prog, description=desc)
    if mode == 'localization':
        ap.add_argument('start_pose', nargs='*', metavar='X Y YAW',
                        help='vị trí robot lúc bật trên bản đồ (mét, mét, độ); bỏ trống = chỗ xuất phát của bản đồ')
        ap.add_argument('--map', '--ban-do', dest='map',
                        help='thư mục bản đồ (có rtabmap.db), hoặc vkist_floor2 = bản đồ có sẵn trong gói; '
                             'bỏ trống = bản đồ mới nhất trong %s/maps' % OUTPUT_ROOT)
    else:
        ap.add_argument('--output', '--ra', dest='output',
                        help='thư mục lưu bản đồ (mặc định %s/maps/<ngày_giờ>)' % OUTPUT_ROOT)
    ap.add_argument('--bag', help='chạy data có sẵn (thư mục bag ROS 2 / file .mcap) thay cho cảm biến thật')
    ap.add_argument('--rate', type=float, help='tốc độ phát bag, vd 0.5 (máy yếu)')
    ap.add_argument('--config', '--cfg', dest='config', default=DEFAULT_CONFIG,
                    help='file cấu hình (mặc định configs/unitree_l2_dual_lidar.yaml)')
    ap.add_argument('--loop', choices=['on', 'off'], help='bật/tắt nối vòng (mặc định theo file cấu hình: on)')
    ap.add_argument('--no-display', '--khong-hien', '--lite', '--nhe', dest='no_display', action='store_true',
                    help='không mở cửa sổ bản đồ (nhẹ nhất; xem bản đồ từ laptop cùng mạng)')
    ap.add_argument('--rviz', action='store_true', help='xem bằng RViz (configs/rviz/map_view.rviz) thay cho cửa sổ bản đồ')
    ap.add_argument('--fullscreen', '--toan-man-hinh', dest='fullscreen', action='store_true',
                    help='mở cửa sổ bản đồ toàn màn hình')
    ap.add_argument('--rotate', '--xoay', dest='rotate', type=float, help='xoay bản đồ trên màn hình (độ)')
    ap.add_argument('--no-pin-cores', dest='no_pin_cores', action='store_true',
                    help='không ghim FAST-LIO2 + RTAB-Map vào các nhân CPU nhanh')
    return ap


def main(mode):
    """Lệnh chính (mode = mapping | localization): chuẩn bị rồi chạy run_pipeline.sh, trả mã thoát của nó."""
    assert mode in ('mapping', 'localization')
    a = build_parser(mode).parse_args()
    if mode == 'localization' and len(a.start_pose) not in (0, 3):
        fail('cần đủ 3 số X Y YAW, hoặc không ghi số nào')

    cfg_path = os.path.abspath(os.path.expanduser(a.config))
    if not os.path.exists(cfg_path):
        fail('không thấy file cấu hình ' + cfg_path)
    cfg = load_yaml(cfg_path)
    check_ros_packages()
    ensure_fastlio(cfg)

    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    rotate = a.rotate
    if mode == 'mapping':
        map_dir = os.path.abspath(os.path.expanduser(a.output or os.path.join(OUTPUT_ROOT, 'maps', stamp)))
        source = 'mới'
    else:
        if a.map in BUNDLED_MAPS or a.map in ('ban_do_nd2', 'gui_robot_ban_do_nd2'):
            key = a.map if a.map in BUNDLED_MAPS else 'vkist_floor2'
            map_dir, source = BUNDLED_MAPS[key], 'bản đồ có sẵn trong gói (%s)' % key
        elif a.map:
            map_dir, source = os.path.abspath(os.path.expanduser(a.map)), 'chỉ định'
        else:
            map_dir, source = latest_map(), 'bản đồ MỚI NHẤT đã vẽ'
            if map_dir is None:
                map_dir, source = BUNDLED_MAPS['vkist_floor2'], 'chưa vẽ bản đồ nào → bản đồ có sẵn trong gói (vkist_floor2)'
        if not os.path.isfile(os.path.join(map_dir, 'rtabmap.db')):
            fail('không có %s/rtabmap.db' % map_dir)
        for key, d in BUNDLED_MAPS.items():
            if rotate is None and os.path.isdir(d) and os.path.samefile(map_dir, d):
                rotate = BUNDLED_ROTATION.get(key)

    env = os.environ.copy()
    env.update({'CONFIG': cfg_path, 'MAP_DIR': map_dir})
    bag = find_bag(a.bag) if a.bag else None
    if bag:
        env['BAG'] = bag
        env.setdefault('ROS_DOMAIN_ID', BAG_DOMAIN_ID)
        if a.rate:
            env['BAG_RATE'] = str(a.rate)
    has_screen = bool(env.get('DISPLAY') or env.get('WAYLAND_DISPLAY'))
    env['VIEWER'] = 'none' if (a.no_display or not has_screen) else ('rviz' if a.rviz else 'window')
    env['VIEW_ROTATE'] = '%g' % (rotate or 0.0)
    if a.fullscreen:
        env['VIEW_FULLSCREEN'] = 'true'
    if a.loop:
        env['LOOP'] = {'on': 'bat', 'off': 'tat'}[a.loop]
    if a.no_pin_cores:
        env['PIN_CORES'] = '0'
    if mode == 'mapping':
        hint = 'python3 run_localization.py' + (' --map ' + map_dir if a.output else '') + \
               (' --bag ' + a.bag if a.bag else '') + (' --config ' + a.config if cfg_path != DEFAULT_CONFIG else '')
        env['LOCALIZATION_HINT'] = hint

    print('== RBV1 %s' % ('VẼ BẢN ĐỒ' if mode == 'mapping' else 'ĐỊNH VỊ'))
    print('   bản đồ   : %s  [%s]' % (map_dir, source))
    print('   cấu hình : %s' % cfg_path)
    print('   dữ liệu  : %s' % (bag or 'CẢM BIẾN THẬT trên robot'))
    print('   ROS_DOMAIN_ID=%s   màn hình: %s' % (env.get('ROS_DOMAIN_ID', '(mặc định 0)'),
          {'none': 'tắt' + ('' if has_screen else ' (máy không có màn hình)'), 'rviz': 'RViz',
           'window': 'cửa sổ bản đồ'}[env['VIEWER']]), flush=True)
    if env['VIEWER'] == 'none':
        print('   Xem bản đồ từ máy khác cùng mạng + cùng ROS_DOMAIN_ID:  python3 src/nodes/map_viewer.py --ros-args '
              '-p xoay:=%g' % (rotate or 0.0))
    if mode == 'localization' and not a.start_pose:
        pose = read_start_pose(map_dir)
        if pose:
            print('   Đặt robot ĐÚNG chỗ + hướng xuất phát của bản đồ (x y góc: %s)' % pose)
    if not bag:
        print('   Dừng: bấm Ctrl+C MỘT lần rồi chờ dòng XONG' + (' (bản đồ tự lưu)' if mode == 'mapping' else ''))
        wait_for_driver(cfg)

    cmd = ['bash', PIPELINE_SCRIPT, mode] + (a.start_pose if mode == 'localization' else [])
    code = run_pipeline(cmd, env)
    if mode == 'mapping':
        print('== [run_mapping] bản đồ: %s' % map_dir)
    return code
