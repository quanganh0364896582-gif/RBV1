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
START_POSE_FILE = 'start_pose.txt'
LEGACY_START_POSE_FILE = 'vi_tri_xuat_phat.txt'   # tên file do gói cũ goi_nhom_dien_tu ghi (đọc bản đồ cũ)
START_POSE_FILES = (START_POSE_FILE, LEGACY_START_POSE_FILE)
PLANAR_PATCH_MARK = b'ep_mat_phang'     # tên tham số đã biên dịch trong FAST-LIO (patch_planar_constraint.py)
LIGHTWEIGHT_PATCH_MARK = b'vkist_body_xyzi'   # tên tham số đã biên dịch trong FAST-LIO (patch_lightweight.py)


def fail(msg):
    """In "ERROR: ..." rồi thoát mã 1."""
    print('ERROR: ' + msg, flush=True)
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
        fail('%s is not a bag file (.mcap/.db3)' % p)
    if not os.path.isdir(p):
        fail('%s not found' % p)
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
        print('   Found bag: ' + found[0])
        return found[0]
    if not found:
        fail('no ROS 2 bag (folder with metadata.yaml) in %s' % p)
    fail('%s contains %d bags, choose one:\n   ' % (p, len(found)) + '\n   '.join(sorted(found)))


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
      mapping.ep_mat_phang     ← scripts/fastlio_patches/patch_planar_constraint.py (yaml: lio.fastlio.mapping.planar_constraint;
                                 thiếu: tham số bị bỏ qua → trôi độ cao)
      publish.vkist_body_xyzi  ← scripts/fastlio_patches/patch_lightweight.py (yaml: lio.use_fastlio_cloud;
                                 thiếu: launch tự dùng cách cũ, nặng hơn)"""
    lio = cfg.get('lio') or {}
    lio_lite = (cfg.get('localization_lite') or {}).get('lio') or {}
    need = []
    if str(((lio.get('fastlio') or {}).get('mapping') or {}).get('planar_constraint', False)).lower() == 'true':
        need.append((PLANAR_PATCH_MARK, 'planar-constraint patch missing'))
    if not skip_lightweight and \
            str(lio.get('use_fastlio_cloud', lio_lite.get('use_fastlio_cloud', False))).lower() == 'true':
        need.append((LIGHTWEIGHT_PATCH_MARK, 'lightweight patch missing'))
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
    reason = 'FAST-LIO2 is not installed' if not fastlio_installed() else \
        'FAST-LIO2 is an old build, ' + fastlio_missing_patches(cfg)
    print('== %s -> INSTALLING with install_fastlio.sh (needs network + sudo password, about 3–10 min)...' % reason,
          flush=True)
    subprocess.call(['bash', INSTALL_SCRIPT], cwd=PKG_DIR)
    if not fastlio_installed() or fastlio_missing_patches(cfg, skip_lightweight=True):
        fail('FAST-LIO2 installation failed – see the messages above')
    if fastlio_missing_patches(cfg):
        print('== NOTE: lightweight patch missing -> still runs, but uses more CPU.', flush=True)


def check_ros_packages():
    """Dừng sớm, báo rõ lệnh apt, nếu thiếu gói ROS 2 bắt buộc (RTAB-Map, robot_localization, map_saver)."""
    need = {'rtabmap_slam': 'ros-jazzy-rtabmap-ros', 'robot_localization': 'ros-jazzy-robot-localization',
            'nav2_map_server': 'ros-jazzy-nav2-map-server'}
    missing = [apt for pkg, apt in need.items() if not glob.glob('/opt/ros/*/share/%s' % pkg)]
    if missing:
        fail('missing ROS 2 packages -> sudo apt install ' + ' '.join(missing))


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
    print('== WAITING FOR DRIVER: %s  (ROS_DOMAIN_ID=%s)' % (' '.join(need), os.environ.get('ROS_DOMAIN_ID', '0')),
          flush=True)
    t0, last = time.time(), -1e9
    try:
        while True:
            have = list_topics()
            missing = [t for t in need if t not in have]
            silent = [] if missing else [t for t in need if not has_data(t)]
            if not missing and not silent:
                print('   Data received: ' + ' '.join(need), flush=True)
                return
            if time.time() - last > 15:
                if missing:
                    print('   Topic %s not found -> start the 2-LiDAR + IMU driver (same ROS_DOMAIN_ID). '
                          'Waited %.0f s, Ctrl+C to quit...' % (' '.join(missing), time.time() - t0), flush=True)
                else:
                    print('   Topic %s EXISTS but carries NO data (driver not running / stopped). Waited %.0f s...'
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
    desc = ('MAPPING (SLAM) with FAST-LIO2 + RTAB-Map. Press Ctrl+C ONCE to stop and save the map.' if mode == 'mapping'
            else 'LOCALIZATION on a saved map (FAST-LIO2 + RTAB-Map + EKF). Publishes /odom 25 Hz + /map. '
                 'Press Ctrl+C ONCE to stop.')
    ap = argparse.ArgumentParser(prog=prog, description=desc)
    if mode == 'localization':
        ap.add_argument('start_pose', nargs='*', metavar='X Y YAW',
                        help='robot pose on the map at start (m, m, deg); empty = start pose of the map')
        ap.add_argument('--map', dest='map',
                        help='map folder (with rtabmap.db), or vkist_floor2 = map bundled with the package; '
                             'empty = newest map in %s/maps' % OUTPUT_ROOT)
    else:
        ap.add_argument('--output', dest='output',
                        help='folder to save the map (default %s/maps/<date_time>)' % OUTPUT_ROOT)
    ap.add_argument('--bag', help='run recorded data (ROS 2 bag folder / .mcap file) instead of live sensors')
    ap.add_argument('--rate', type=float, help='bag playback rate, e.g. 0.5 (slow machine)')
    ap.add_argument('--config', '--cfg', dest='config', default=DEFAULT_CONFIG,
                    help='configuration file (default configs/unitree_l2_dual_lidar.yaml)')
    ap.add_argument('--loop', choices=['on', 'off'], help='loop closure on/off (default from the configuration: on)')
    ap.add_argument('--no-display', '--lite', dest='no_display', action='store_true',
                    help='do not open the map window (lightest; view the map from a laptop on the same network)')
    ap.add_argument('--rviz', action='store_true', help='view with RViz (configs/rviz/map_view.rviz) instead of the map window')
    ap.add_argument('--fullscreen', dest='fullscreen', action='store_true', help='open the map window fullscreen')
    ap.add_argument('--rotate', dest='rotate', type=float, help='rotate the map on screen (degrees)')
    ap.add_argument('--no-pin-cores', dest='no_pin_cores', action='store_true',
                    help='do not pin FAST-LIO2 + RTAB-Map to the fast CPU cores')
    return ap


def main(mode):
    """Lệnh chính (mode = mapping | localization): chuẩn bị rồi chạy run_pipeline.sh, trả mã thoát của nó."""
    assert mode in ('mapping', 'localization')
    a = build_parser(mode).parse_args()
    if mode == 'localization' and len(a.start_pose) not in (0, 3):
        fail('give all 3 numbers X Y YAW, or none')

    cfg_path = os.path.abspath(os.path.expanduser(a.config))
    if not os.path.exists(cfg_path):
        fail('configuration file not found: ' + cfg_path)
    cfg = load_yaml(cfg_path)
    check_ros_packages()
    ensure_fastlio(cfg)

    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    rotate = a.rotate
    if mode == 'mapping':
        map_dir = os.path.abspath(os.path.expanduser(a.output or os.path.join(OUTPUT_ROOT, 'maps', stamp)))
        source = 'new'
    else:
        if a.map in BUNDLED_MAPS:
            map_dir, source = BUNDLED_MAPS[a.map], 'bundled with the package (%s)' % a.map
        elif a.map:
            map_dir, source = os.path.abspath(os.path.expanduser(a.map)), 'given'
        else:
            map_dir, source = latest_map(), 'NEWEST saved map'
            if map_dir is None:
                map_dir, source = BUNDLED_MAPS['vkist_floor2'], 'no map saved yet -> bundled map (vkist_floor2)'
        if not os.path.isfile(os.path.join(map_dir, 'rtabmap.db')):
            fail('%s/rtabmap.db not found' % map_dir)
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
        env['LOOP'] = a.loop
    if a.no_pin_cores:
        env['PIN_CORES'] = '0'
    if mode == 'mapping':
        hint = 'python3 run_localization.py' + (' --map ' + map_dir if a.output else '') + \
               (' --bag ' + a.bag if a.bag else '') + (' --config ' + a.config if cfg_path != DEFAULT_CONFIG else '')
        env['LOCALIZATION_HINT'] = hint

    print('== RBV1 %s' % ('MAPPING' if mode == 'mapping' else 'LOCALIZATION'))
    print('   map      : %s  [%s]' % (map_dir, source))
    print('   config   : %s' % cfg_path)
    print('   data     : %s' % (bag or 'LIVE SENSORS on the robot'))
    print('   ROS_DOMAIN_ID=%s   display: %s' % (env.get('ROS_DOMAIN_ID', '(default 0)'),
          {'none': 'off' + ('' if has_screen else ' (no screen on this machine)'), 'rviz': 'RViz',
           'window': 'map window'}[env['VIEWER']]), flush=True)
    if env['VIEWER'] == 'none':
        print('   View the map from another machine (same network + ROS_DOMAIN_ID):  '
              'python3 src/nodes/map_viewer.py --ros-args -p rotation_deg:=%g' % (rotate or 0.0))
    if mode == 'localization' and not a.start_pose:
        pose = read_start_pose(map_dir)
        if pose:
            print('   Place the robot EXACTLY at the start position + heading of the map (x y yaw: %s)' % pose)
    if not bag:
        print('   Stop: press Ctrl+C ONCE, then wait for the DONE line' +
              (' (the map is saved automatically)' if mode == 'mapping' else ''))
        wait_for_driver(cfg)

    cmd = ['bash', PIPELINE_SCRIPT, mode] + (a.start_pose if mode == 'localization' else [])
    code = run_pipeline(cmd, env)
    if mode == 'mapping':
        print('== [run_mapping] map: %s' % map_dir)
    return code
