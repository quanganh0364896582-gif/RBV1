# =====================================================================
#  slam_localization.launch.py – khởi động các node ROS 2 của RBV1 (FAST-LIO2 + RTAB-Map)
# =====================================================================
#  [điều chỉnh từ GitHub] gốc: https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_examples/launch/lidar3d.launch.py
#  Mọi thông số đọc từ file cấu hình (configs/unitree_l2_dual_lidar.yaml). Với cấu hình mặc định, launch bật:
#    src/nodes/dual_lidar_merger.py       ghép LiDAR sau vào khung LiDAR trước (giữ thời gian từng điểm)
#    fast_lio/fastlio_mapping         [GitHub hku-mars/FAST_LIO, có vá] odometry LiDAR + IMU 12 Hz, TF camera_init → body
#    rtabmap_slam/rtabmap             [GitHub introlab/rtabmap_ros] đồ thị keyframe, nối vòng LiDAR, lưới 2D /map,
#                                     rtabmap.db; chế độ định vị: nạp rtabmap.db, phát TF map → camera_init
#    src/nodes/fastlio_odom_relay.py   đổi /Odometry của FAST-LIO2 từ khung body sang base_link cho ekf_node
#    robot_localization/ekf_node      [GitHub cra-ros-pkg/robot_localization] ghép FAST-LIO2 + con quay IMU,
#                                     phát /odom 25 Hz (nav_msgs/Odometry, khung map → base_link) cho planner
#    tf2_ros/static_transform_publisher  vị trí lắp LiDAR, IMU (frames.publish_static_tf: true)
#  Dự phòng (tự bật khi FAST-LIO trên máy chưa vá nhẹ / cấu hình không dùng FAST-LIO trực tiếp):
#    icp_odometry / lidar_deskewing / point_cloud_aggregator của RTAB-Map.
#
#  Đọc file này từ hàm launch_setup() (gần cuối): đọc cấu hình → tạo node đường chạy chính → tạo node dự phòng.
#    A. Hàm phụ nhỏ   B. Đọc cấu hình (load_config, resolve_settings)   C. Đường chạy chính   D. Đường dự phòng
#  Thuật ngữ (odometry, TF, nối vòng, sửa méo...): docs/GLOSSARY.md
#
#  Thường được src/pipeline/run_pipeline.sh gọi. Chạy tay:
#    ros2 launch launch/slam_localization.launch.py config:=configs/unitree_l2_dual_lidar.yaml \
#        localization:=false database:=/path/to/rtabmap.db [loop:=on|off]
# =====================================================================
import math
import os
from types import SimpleNamespace

import yaml
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HIDDEN_NS = '/_vkist/'   # tiền tố topic ẩn (ROS 2 ẩn tên bắt đầu bằng '_' khỏi ros2 topic list)
NODES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'nodes')   # node Python của gói
RTABMAP_UNUSED_TOPICS = [
    # đầu ra (chỉ gửi khi có người nghe)
    'info', 'mapData', 'mapGraph', 'mapOdomCache', 'mapPath', 'labels', 'landmarks', 'localization_pose',
    'local_grid_empty', 'local_grid_ground', 'local_grid_obstacle', 'global_path', 'global_path_nodes', 'local_path',
    'local_path_nodes', 'goal_out', 'goal_reached', 'grid_prob_map', 'cloud_map', 'cloud_obstacles', 'cloud_ground',
    'octomap_binary', 'octomap_full', 'octomap_grid', 'octomap_ground', 'octomap_obstacles', 'octomap_occupied_space',
    'octomap_empty_space', 'octomap_global_frontier_space', 'elevation_map',
    # đầu vào tuỳ chọn (mục tiêu, GPS, thẻ AprilTag/ArUco… – robot không dùng)
    'goal', 'goal_node', 'gps/fix', 'global_pose', 'env_sensor', 'user_data_async', 'landmark_detection',
    'landmark_detections', 'tag_detections', 'apriltag/detections', 'aruco/detections', 'aruco_opencv/detections',
    'aruco_markers/detections', 'aruco_interfaces/detections', 'fiducial_transforms', 'rtabmap/republish_node_data']
FASTLIO_UNUSED_TOPICS = ['cloud_registered', 'cloud_registered_body', 'cloud_effected', 'Laser_map', 'path']
# Khoá tiếng Anh trong yaml (lio.fastlio) → tên tham số ĐÃ BIÊN DỊCH trong FAST-LIO (bản vá patch_planar_constraint.py).
# Giữ nguyên tên đã biên dịch vì ~/vkist_ws dùng chung với gói goi_nhom_dien_tu (đổi tên phải build lại FAST-LIO).
FASTLIO_PARAM_ALIASES = {'mapping.planar_constraint': 'mapping.ep_mat_phang'}
FASTLIO_PLANAR_PARAM = 'mapping.ep_mat_phang'


# ===================================================================== A. Hàm phụ nhỏ
def _hide_topics(node_name, topics):
    """Remap: mỗi topic phụ /<tên> → /_vkist/<node_name>/<tên> (ẩn khỏi ros2 topic list)."""
    remaps = []
    for t in topics:
        suffix = t[len(node_name) + 1:] if t.startswith(node_name + '/') else t     # /rtabmap/x → /_vkist/rtabmap/x
        remaps.append(('/' + t, HIDDEN_NS + node_name + '/' + suffix))
    return remaps


def _bool(v):
    """Giá trị yaml (true / "true" / 1 / yes) → bool."""
    return str(v).lower() in ('1', 'true', 'yes')


def _rpy(t):
    """Ma trận xoay 3×3 + vector dịch từ {x,y,z,roll,pitch,yaw} (quy ước ROS: R = Rz(yaw)·Ry(pitch)·Rx(roll))."""
    cr, sr = math.cos(float(t['roll'])), math.sin(float(t['roll']))
    cp, sp = math.cos(float(t['pitch'])), math.sin(float(t['pitch']))
    cy, sy = math.cos(float(t['yaw'])), math.sin(float(t['yaw']))
    R = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
         [-sp, cp * sr, cp * cr]]
    return R, [float(t['x']), float(t['y']), float(t['z'])]


def _flatten_params(d, prefix=''):
    """{'common': {'time_sync_en': False}} → {'common.time_sync_en': False} (tên tham số ROS của FAST-LIO)."""
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(_flatten_params(v, prefix + k + '.'))
        else:
            out[prefix + k] = [float(x) for x in v] if isinstance(v, list) else v
    return out


def _merge_into(base, overrides):
    """Ghi đè đệ quy (chỉ các khoá có trong 'overrides'): mục localization_lite → phần chung của yaml."""
    for k, v in overrides.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge_into(base[k], v)
        else:
            base[k] = v


def _flat_names(d, prefix=''):
    """Liệt kê tên khoá lồng nhau để in ra: {'lio': {'fastlio': {'max_iteration': 3}}} → ['lio.fastlio.max_iteration=3']."""
    out = []
    for k, v in d.items():
        out += _flat_names(v, prefix + k + '.') if isinstance(v, dict) else ['%s%s=%s' % (prefix, k, v)]
    return out


def _fastlio_has_lightweight_patch():
    """True nếu FAST-LIO trên máy đã vá nhẹ (scripts/fastlio_patches/patch_lightweight.py: có tham số publish.vkist_body_xyzi trong file chạy)."""
    try:
        p = os.path.join(get_package_prefix('fast_lio'), 'lib', 'fast_lio', 'fastlio_mapping')
        with open(p, 'rb') as f:
            return b'vkist_body_xyzi' in f.read()
    except Exception:
        return False


def _xyzrpy(t):
    """{x, y, z, roll, pitch, yaw} → danh sách 6 số thực, đúng thứ tự mà các node trong src/nodes nhận."""
    return [float(t[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]


def _static_tf(parent, child, t, use_sim_time):
    """Node tf2_ros phát TF tĩnh parent → child từ {x, y, z, roll, pitch, yaw} (vị trí lắp cảm biến)."""
    return Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--x', str(t['x']), '--y', str(t['y']), '--z', str(t['z']),
                   '--roll', str(t['roll']), '--pitch', str(t['pitch']), '--yaw', str(t['yaw']),
                   '--frame-id', parent, '--child-frame-id', child])


def _package_node(file_name, use_sim_time, params):
    """Chạy một node Python của gói (src/nodes/<file_name>) với các tham số ROS trong params."""
    cmd = ['python3', os.path.join(NODES_DIR, file_name), '--ros-args',
           '-p', 'use_sim_time:=%s' % str(use_sim_time).lower()]
    for name, value in params.items():
        cmd += ['-p', '%s:=%s' % (name, value)]
    return ExecuteProcess(cmd=cmd, output='screen')


# ===================================================================== B. Đọc cấu hình
def load_config(context):
    """Đọc file yaml, trả về (cfg, localization). Khi định vị, mục localization_lite ghi đè lên phần chung."""
    with open(LaunchConfiguration('config').perform(context), encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    loc_arg = LaunchConfiguration('localization').perform(context)
    localization = _bool(loc_arg) if loc_arg != '' else _bool(cfg['run']['localization'])

    # Định vị phải kịp thời gian thực trên máy robot → dùng thông số nhẹ hơn. Vẽ bản đồ không bị ảnh hưởng.
    lite = cfg.get('localization_lite') or {}
    if localization and _bool(lite.get('enabled', False)):
        overrides = {k: v for k, v in lite.items() if k != 'enabled'}
        _merge_into(cfg, overrides)
        print('[slam_localization] localization_lite: ' + ' '.join(_flat_names(overrides)))
    return cfg, localization


def resolve_settings(context, cfg, localization):
    """Tính một lần mọi lựa chọn dùng chung cho các hàm tạo node (topic, khung toạ độ, nhánh nào được bật)."""
    s = SimpleNamespace(localization=localization)
    s.cfg_path = LaunchConfiguration('config').perform(context)
    run = cfg['run']
    s.database = os.path.abspath(LaunchConfiguration('database').perform(context) or run['database'])
    s.use_sim_time = run.get('source', 'live') == 'bag'
    s.loop_mode = _loop_mode(context, cfg)

    frames = cfg['frames']
    s.base = frames['base']
    s.map_frame, s.odom_frame = frames.get('map', 'map'), frames.get('odom', 'odom')

    # --- LiDAR trước: mục lidar1. Cấu hình kiểu cũ (topics.lidar + frames.lidar + tf_base_to_lidar) vẫn đọc được.
    L1 = cfg.get('lidar1')
    if L1:
        s.lidar_topic, s.lidar_frame, s.tf_lidar1 = L1['topic'], L1['frame'], L1.get('tf_base_to_lidar1')
    else:
        s.lidar_topic, s.lidar_frame, s.tf_lidar1 = cfg['topics']['lidar'], frames['lidar'], cfg.get('tf_base_to_lidar')
    # --- LiDAR sau (tuỳ chọn)
    L2 = cfg.get('lidar2') or {}
    s.lidar2 = _bool(L2.get('enabled', False))
    s.lidar2_topic = L2['topic'] if s.lidar2 else None
    # Hệ số hiệu chỉnh cự ly từng LiDAR: tham số launch (hệ số lưu cùng bản đồ, khi định vị) ưu tiên hơn yaml
    s.range_scale_front = float(LaunchConfiguration('range_scale_front').perform(context).strip()
                                or (L1 or {}).get('range_scale', 1.0))
    s.range_scale_rear = float(LaunchConfiguration('range_scale_rear').perform(context).strip()
                               or L2.get('range_scale', 1.0))

    # --- Thông số chung của LiDAR
    L = cfg['lidar']
    s.voxel_size = float(L['voxel_size'])
    s.deskewing, s.deskewing_slerp = _bool(L['deskewing']), _bool(L['deskewing_slerp'])
    # IMU có thể tới trễ (driver gửi dồn đợt): chờ TF lâu hơn và để hàng đợi dài hơn thì không bỏ lần quét nào
    s.tf_wait = float(L.get('tf_wait', 0.2))
    s.scan_queue = int(L.get('scan_queue', 5))
    s.queue_params = ({'topic_queue_size': s.scan_queue, 'sync_queue_size': s.scan_queue}
                      if 'scan_queue' in L else {})

    # --- FAST-LIO2: đo đường bằng LiDAR + IMU (có gia tốc kế) nên không bị "mù" ở hành lang dài như icp_odometry.
    LIO = cfg.get('lio') or {}
    s.lio = _bool(LIO.get('enabled', False))
    s.lio_frame = LIO.get('odom_frame', 'camera_init')
    # lio.mode: direct = RTAB-Map dùng thẳng vị trí FAST-LIO qua TF. Cây TF: map → camera_init → body → base_link
    #           guess  = FAST-LIO chỉ làm điểm đoán cho icp_odometry: map → odom_icp → camera_init → body → base_link
    s.lio_direct = s.lio and str(LIO.get('mode', 'guess')).lower() == 'direct'
    if s.lio and s.odom_frame == s.lio_frame:
        s.odom_frame = 'odom_icp'        # icp_odometry không được phát trùng tên khung với FAST-LIO
    # fastlio_cloud: RTAB-Map nhận thẳng đám điểm FAST-LIO đã sửa méo (2 LiDAR đã ghép, cùng giờ với vị trí nên không
    #   phải chờ TF) → không cần các node dự phòng ở phần D. Cần bản vá patch_lightweight.py; thiếu thì tự dùng dự phòng.
    s.fastlio_cloud = s.lio_direct and _bool(LIO.get('use_fastlio_cloud', False))
    if s.fastlio_cloud and not _fastlio_has_lightweight_patch():
        print('[slam_localization] NOTE: lio.use_fastlio_cloud is true but FAST-LIO on this machine lacks the '
              'lightweight patch (no publish.vkist_body_xyzi parameter) -> falling back to lidar_deskewing + '
              'point_cloud_aggregator. Reinstall once: bash scripts/install_fastlio.sh')
        s.fastlio_cloud = False

    # --- IMU. IMU HWT905 không gửi hướng → khi có node cần hướng thì chạy thêm bộ lọc Madgwick (<topic>/filtered).
    s.imu_raw_topic = cfg['topics'].get('imu') or ''
    s.imu_used = s.imu_raw_topic != ''
    # Chế độ direct không node nào cần hướng: FAST-LIO dùng IMU thô, RTAB-Map ép 2D (Reg/Force3DoF) nên bỏ qua IMU
    s.rtabmap_uses_imu = s.imu_used and (not s.lio_direct or _bool(LIO.get('rtabmap_use_imu', False)))
    s.imu_filter = (s.imu_used and _bool(cfg['topics'].get('imu_filter', False))
                    and (s.rtabmap_uses_imu or not s.lio_direct))
    s.imu_topic = s.imu_raw_topic.rstrip('/') + '/filtered' if s.imu_filter else s.imu_raw_topic

    # --- Sửa méo dự phòng: lidar_deskewing cần một khung "đứng yên" trong lúc quét (của FAST-LIO, hoặc dựng từ IMU)
    if s.lio:
        s.fixed_frame = s.lio_frame
    else:
        s.fixed_frame = s.base + '_stabilized' if s.imu_used else ''
    s.deskew_node = bool(s.fixed_frame) and s.deskewing and not s.fastlio_cloud

    # --- Đám điểm đưa vào RTAB-Map
    if s.fastlio_cloud:
        s.scan_topic = HIDDEN_NS + 'fastlio/cloud_registered_body'
    elif s.lidar2:
        s.scan_topic = '/lidar_combined'
    else:
        s.scan_topic = _deskewed(s, s.lidar_topic)
    print('[slam_localization] RTAB-Map LiDAR input: %s | Madgwick filter: %s | RTAB-Map uses IMU: %s'
          % (s.scan_topic, 'ON' if s.imu_filter else 'off', 'yes' if s.rtabmap_uses_imu else 'no'))
    return s


def _loop_mode(context, cfg):
    """Nối vòng: 'on' | 'off' | '' (không khai). Tham số launch loop:= ưu tiên hơn loop_closure.enabled trong yaml."""
    mode = LaunchConfiguration('loop').perform(context).strip().lower()
    loop_cfg = cfg.get('loop_closure') or {}
    if not mode and 'enabled' in loop_cfg:
        mode = 'on' if _bool(loop_cfg['enabled']) else 'off'
    if mode not in ('', 'on', 'off'):
        raise RuntimeError("launch argument loop must be 'on' or 'off', not '%s'" % mode)
    return mode


def _deskewed(s, topic):
    """Tên topic sau khi sửa méo (giữ nguyên nếu không chạy node sửa méo)."""
    return topic + '/deskewed' if s.deskew_node else topic


# ===================================================================== C. Đường chạy chính
def fastlio_nodes(cfg, s):
    """Ghép 2 LiDAR (dual_lidar_merger.py) + FAST-LIO2 + TF tĩnh body → base_link."""
    LIO = cfg['lio']
    nodes = []
    param_files, params = _fastlio_params(LIO, s)

    if _bool(LIO.get('dual_lidar', False)) and s.lidar2:
        nodes.append(_package_node('dual_lidar_merger.py', s.use_sim_time, {
            'front_topic': s.lidar_topic, 'rear_topic': s.lidar2_topic, 'out_topic': '/lidar_lio/points',
            'tf_front': _xyzrpy(s.tf_lidar1), 'tf_rear': _xyzrpy(cfg['lidar2']['tf_base_to_lidar2']),
            'range_scale_front': s.range_scale_front, 'range_scale_rear': s.range_scale_rear}))
        params['common.lid_topic'] = '/lidar_lio/points'
    if s.fastlio_cloud:   # phát đám điểm đã sửa méo (khung body, chỉ x y z intensity) cho RTAB-Map
        params.update({'publish.scan_publish_en': True, 'publish.scan_bodyframe_pub_en': True,
                       'publish.dense_publish_en': False, 'publish.vkist_body_xyzi': True})

    # passive: các luồng song song (OpenMP) của FAST-LIO ngủ khi chờ việc thay vì quay vòng giữ chỗ → bớt CPU
    omp = str(LIO.get('omp_wait_policy', '') or '').strip()
    nodes.append(Node(package='fast_lio', executable='fastlio_mapping', output='screen',
                      parameters=param_files + [params],
                      remappings=_hide_topics('fastlio', FASTLIO_UNUSED_TOPICS),
                      additional_env={'OMP_WAIT_POLICY': omp.upper()} if omp else None))
    if not param_files:
        print('[slam_localization] FAST-LIO: imu_topic=%s lid_topic=%s extrinsic_T=%s extrinsic_R=%s'
              % (params['common.imu_topic'], params['common.lid_topic'],
                 params['mapping.extrinsic_T'], params['mapping.extrinsic_R']))
    nodes.append(_static_tf(LIO.get('body_frame', 'body'), s.base, LIO['tf_body_to_base'], s.use_sim_time))
    return nodes


def _fastlio_params(LIO, s):
    """Thông số FAST-LIO, trả về (danh sách file, dict tham số). Lấy từ mục lio.fastlio của yaml chính;
    không có mục này thì dùng file riêng lio.config."""
    params = {'use_sim_time': s.use_sim_time}
    if not isinstance(LIO.get('fastlio'), dict):
        return [_find_config_file(str(LIO['config']), s.cfg_path)], params

    fl = _flatten_params(LIO['fastlio'])
    for key, compiled in FASTLIO_PARAM_ALIASES.items():     # tên tiếng Anh trong yaml → tên đã biên dịch
        if key in fl:
            fl[compiled] = fl.pop(key)
    fl.setdefault('common.imu_topic', s.imu_raw_topic)
    fl.setdefault('common.lid_topic', s.lidar_topic)
    # Vị trí LiDAR trước trong khung IMU (extrinsic) = (base trong khung body) ∘ (LiDAR trong khung base)
    if 'mapping.extrinsic_T' not in fl or 'mapping.extrinsic_R' not in fl:
        Rb, tb = _rpy(LIO['tf_body_to_base'])
        Rl, tl = _rpy(s.tf_lidar1)
        R = [[sum(Rb[i][k] * Rl[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        t = [sum(Rb[i][k] * tl[k] for k in range(3)) + tb[i] for i in range(3)]
        fl.setdefault('mapping.extrinsic_T', [round(v, 4) + 0.0 for v in t])
        fl.setdefault('mapping.extrinsic_R', [round(v, 4) + 0.0 for row in R for v in row])
    params.update(fl)
    return [], params


def _find_config_file(name, cfg_path):
    """Đường dẫn file cấu hình phụ: tìm cạnh file cấu hình chính, rồi trong configs/ của gói."""
    if not os.path.isabs(name):
        for folder in (os.path.dirname(os.path.abspath(cfg_path)),
                       os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'configs')):
            if os.path.exists(os.path.join(folder, name)):
                return os.path.join(folder, name)
    return name


def rtabmap_node(cfg, s):
    """RTAB-Map: nối vòng, dựng bản đồ 2D /map (vẽ bản đồ) hoặc bám theo bản đồ đã lưu (định vị)."""
    params = {
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_odom_info': True,
        'subscribe_scan_cloud': True,
        'map_frame_id': s.map_frame,
        'odom_sensor_sync': True,
        'database_path': s.database,
        'RGBD/ProximityMaxGraphDepth': '0',
        'RGBD/ProximityPathMaxNeighbors': '1',
        'RGBD/AngularUpdate': '0.05',
        'RGBD/LinearUpdate': '0.05',
        'Mem/NotLinkedNodesKept': 'false',
        'Mem/STMSize': '30',
        'Reg/Strategy': '1',
        'Icp/CorrespondenceRatio': str(cfg['lidar']['min_loop_closure_overlap']),
    }
    if s.lio_direct:
        params.update({'subscribe_odom_info': False, 'odom_frame_id': s.lio_frame})
    # Mục rtabmap: của yaml. Khoá có "/" (Grid/..., RGBD/...) là tham số thư viện RTAB-Map → chuỗi;
    # khoá không có "/" là tham số ROS của node → giữ nguyên kiểu số/bool.
    params.update({k: (str(v) if '/' in k else v) for k, v in cfg.get('rtabmap', {}).items()})
    params.update(_loop_closure_params(s))
    if s.localization:
        # RTAB-Map tự nạp tham số lưu trong rtabmap.db cho khoá nào không đặt ở đây. Bản đồ vẽ với loop = off sẽ tắt
        # luôn việc dò chỗ cũ khi định vị → đặt rõ về mặc định của RTAB-Map.
        params.setdefault('RGBD/ProximityBySpace', 'true')
        params.setdefault('Rtabmap/LoopThr', '0.11')
        params['Mem/IncrementalMemory'] = 'False'        # chỉ đọc bản đồ, không thêm vào
        params['Mem/InitWMWithAllNodes'] = 'True'
        p = cfg.get('initial_pose') or {}
        if p:                                            # định dạng RTAB-Map: "x y z roll pitch yaw"
            params['initial_pose'] = '%f %f 0 0 0 %f' % (
                float(p.get('x', 0)), float(p.get('y', 0)), float(p.get('yaw', 0)))

    return Node(package='rtabmap_slam', executable='rtabmap', output='screen',
                parameters=[_shared_rtabmap_params(s), params],
                remappings=_rtabmap_remappings(s) + _hide_topics('rtabmap', RTABMAP_UNUSED_TOPICS) + _hide_map(s),
                arguments=[] if s.localization else ['-d'])       # -d: xoá database cũ, vẽ bản đồ mới


def _loop_closure_params(s):
    """Tham số nối vòng theo s.loop_mode.
    RGBD/OptimizeMaxError = ngưỡng loại nối vòng làm bản đồ sai nhiều: vẽ 2.5, định vị 1 (lý do: docs/CONFIGURATION.md)."""
    if not s.loop_mode:
        return {}
    params = {'RGBD/LoopClosureIdentityGuess': 'false',
              'RGBD/OptimizeMaxError': '1' if s.localization else '2.5'}
    if s.loop_mode == 'on':
        params['odom_tf_angular_variance'] = 0.0001      # tin góc FAST-LIO hơn → nối vòng khó bẻ góc phòng
    elif not s.localization:                             # định vị luôn cần dò chỗ cũ để bám bản đồ → không tắt
        params.update({'RGBD/ProximityBySpace': 'false', 'Rtabmap/LoopThr': '1'})
    return params


def _shared_rtabmap_params(s):
    """Tham số chung của rtabmap và icp_odometry (ICP: giữ như lidar3d.launch.py gốc)."""
    params = {
        'use_sim_time': s.use_sim_time,
        'frame_id': s.base,
        'qos': 1,
        'approx_sync': False,
        'wait_for_transform': s.tf_wait,
        'Icp/PointToPlane': 'true',
        'Icp/Iterations': '10',
        'Icp/VoxelSize': str(s.voxel_size),
        'Icp/Epsilon': '0.001',
        'Icp/PointToPlaneK': '20',
        'Icp/PointToPlaneRadius': '0',
        'Icp/MaxTranslation': '3',
        'Icp/MaxCorrespondenceDistance': str(s.voxel_size * 10.0),
        'Icp/Strategy': '1',
        'Icp/OutlierRatio': '0.7',
    }
    if s.lio:   # sàn phẳng: chỉ x, y, góc quay; một lần khớp ICP không được nhảy quá 1 m so với vị trí FAST-LIO
        params['Reg/Force3DoF'] = 'true'
        params['Icp/MaxTranslation'] = '1'
    return params


def _rtabmap_remappings(s):
    """Đổi tên topic vào của rtabmap / icp_odometry. 'scan' (LiDAR 2D) không dùng → tên giả, tránh nghe nhầm."""
    imu = s.imu_topic if s.rtabmap_uses_imu else HIDDEN_NS + 'rtabmap/imu_not_used'
    return [('odom', 'icp_odom'), ('imu', imu), ('scan', 'scan_2d_not_used'), ('scan_cloud', s.scan_topic)]


def _hide_map(s):
    """Chạy qua run_on_command.py: chương trình đó tự phát /map từ map.pgm → ẩn /map của RTAB-Map để không phát trùng."""
    if not (s.localization and os.environ.get('VKIST_HIDE_RTABMAP_MAP', '') == '1'):
        return []
    print('[slam_localization] /map is published by the command listener (map.pgm); RTAB-Map /map -> %srtabmap/map'
          % HIDDEN_NS)
    return [('map', HIDDEN_NS + 'rtabmap/map')]


def sensor_tf_nodes(cfg, s):
    """TF tĩnh: vị trí lắp LiDAR trước / sau và IMU so với base_link."""
    frames = cfg['frames']
    imu_frame, lidar_to_imu = frames.get('imu'), cfg.get('tf_lidar_to_imu')
    nodes = []
    if _bool(frames.get('publish_static_tf', False)):
        nodes.append(_static_tf(s.base, s.lidar_frame, s.tf_lidar1, s.use_sim_time))
        if s.lidar2 and cfg['lidar2'].get('tf_base_to_lidar2'):
            nodes.append(_static_tf(s.base, cfg['lidar2']['frame'], cfg['lidar2']['tf_base_to_lidar2'], s.use_sim_time))
        if frames.get('tf_base_to_imu') and imu_frame and not lidar_to_imu:
            nodes.append(_static_tf(s.base, imu_frame, frames['tf_base_to_imu'], s.use_sim_time))
    if lidar_to_imu and imu_frame:       # (tuỳ chọn) IMU nằm trong LiDAR: khai vị trí so với LiDAR
        nodes.append(_static_tf(s.lidar_frame, imu_frame, lidar_to_imu, s.use_sim_time))
    return nodes


def odometry_nodes(cfg, s):
    """/odom cho planner: fastlio_odom_relay.py + robot_localization ekf_node (mục odom_ekf: của yaml)."""
    LIO = cfg['lio']
    odom_topic = LIO.get('odom_topic', '/odom')
    if not odom_topic:
        return []
    try:
        get_package_prefix('robot_localization')
    except Exception:
        raise RuntimeError('robot_localization is not installed (needed for /odom): '
                           'sudo apt install ros-jazzy-robot-localization')
    E = dict(cfg.get('odom_ekf') or {})
    relay_topic = HIDDEN_NS + 'odom_ekf/input'
    ekf_params = {
        'use_sim_time': s.use_sim_time,
        'frequency': float(E.pop('frequency', 25.0)),
        'two_d_mode': True,
        'publish_tf': False,                    # TF do FAST-LIO2 + RTAB-Map phát
        'map_frame': s.map_frame,
        'odom_frame': 'odom_ekf_unused',        # không phát TF nên tên này không dùng tới
        'base_link_frame': s.base,
        # khung map = đã cộng phần sửa của RTAB-Map (EKF tự đổi khung bằng TF map → camera_init)
        'world_frame': s.map_frame if _bool(LIO.get('odom_in_map_frame', False)) else s.lio_frame,
        'odom0': relay_topic,                   # vị trí FAST-LIO2 đã đổi sang base_link: lấy x, y, yaw
        #               x     y     z      roll   pitch  yaw   vx     vy     vz     vr     vp     vyaw   ax     ay     az
        'odom0_config': [True, True, False, False, False, True, False, False, False, False, False, False, False, False, False],
        'odom0_differential': False,
        'odom0_queue_size': 20,
        'imu0': s.imu_raw_topic,                # chỉ con quay trục z (IMU HWT905 không có hướng)
        'imu0_config': [False] * 11 + [True] + [False] * 3,
        'imu0_differential': False,
        'imu0_remove_gravitational_acceleration': False,
        'imu0_queue_size': 50,
    }
    ekf_params.update(E)                        # khoá khác trong odom_ekf: ghi đè / thêm tham số ekf_node
    relay = _package_node('fastlio_odom_relay.py', s.use_sim_time, {
        'input': '/Odometry', 'output': relay_topic, 'base_frame': s.base,
        'body_to_base': _xyzrpy(LIO['tf_body_to_base'])})
    ekf = Node(package='robot_localization', executable='ekf_node', name='odom_ekf', output='screen',
               parameters=[ekf_params],
               remappings=[('odometry/filtered', odom_topic),
                           ('diagnostics', HIDDEN_NS + 'odom_ekf/diagnostics'),
                           ('set_pose', HIDDEN_NS + 'odom_ekf/set_pose')])
    return [relay, ekf]


# ===================================================================== D. Đường dự phòng
# Với cấu hình mặc định, các hàm dưới đây KHÔNG tạo node nào. Chúng chỉ chạy khi FAST-LIO chưa có bản vá nhẹ,
# hoặc cấu hình tắt FAST-LIO / dùng lio.mode: guess (theo ví dụ GitHub lidar3d.launch.py, lidar3d_assemble_x2.launch.py).
def icp_odometry_node(cfg, s):
    """icp_odometry của RTAB-Map: đo đường bằng cách khớp các lần quét liên tiếp."""
    params = {
        'expected_update_rate': float(cfg['lidar']['expected_update_rate']),
        'deskewing': (not s.fixed_frame) and s.deskewing and not s.lidar2,
        'odom_frame_id': s.odom_frame,
        'guess_frame_id': s.fixed_frame,
        'deskewing_slerp': s.deskewing_slerp,
        'Odom/ScanKeyFrameThr': '0.4',
        'OdomF2M/ScanSubtractRadius': str(s.voxel_size),
        'OdomF2M/ScanMaxSize': '15000',
        'OdomF2M/BundleAdjustment': 'false',
        'Icp/CorrespondenceRatio': '0.01',
    }
    if s.imu_used:
        params['wait_imu_to_init'] = True
    params.update({k: str(v) for k, v in (cfg.get('icp_odometry') or {}).items()})   # mục icp_odometry: của yaml
    params.update(s.queue_params)
    return Node(package='rtabmap_odom', executable='icp_odometry', output='screen',
                parameters=[_shared_rtabmap_params(s), params], remappings=_rtabmap_remappings(s))


def fallback_lidar_nodes(s):
    """Sửa méo từng LiDAR (lidar_deskewing) và ghép 2 LiDAR (point_cloud_aggregator) cho RTAB-Map."""
    nodes = []
    if s.lidar2 and not s.fastlio_cloud:
        # respawn: point_cloud_aggregator bản apt tự chết khi ~5 s không có dữ liệu → cho tự bật lại
        nodes.append(Node(
            package='rtabmap_util', executable='point_cloud_aggregator', output='screen',
            respawn=True, respawn_delay=1.0,
            parameters=[{'use_sim_time': s.use_sim_time, 'approx_sync': True, 'count': 2,
                         'frame_id': s.base, 'fixed_frame_id': s.fixed_frame, 'wait_for_transform': s.tf_wait,
                         **s.queue_params}],
            remappings=[('cloud1', _deskewed(s, s.lidar_topic)), ('cloud2', _deskewed(s, s.lidar2_topic)),
                        ('combined_cloud', s.scan_topic)]))
    if s.deskew_node:
        lidars = [('lidar_deskewing', s.lidar_topic)] + ([('lidar2_deskewing', s.lidar2_topic)] if s.lidar2 else [])
        for name, topic in lidars:
            nodes.append(Node(
                package='rtabmap_util', executable='lidar_deskewing', name=name, output='screen',
                parameters=[{'use_sim_time': s.use_sim_time,
                             'fixed_frame_id': s.fixed_frame,
                             'wait_for_transform': s.tf_wait,
                             'queue_size': s.scan_queue,
                             'slerp': s.deskewing_slerp}],
                # input_scan (LiDAR 2D) không dùng → tên ẩn
                remappings=[('input_cloud', topic), ('input_scan', HIDDEN_NS + name + '/input_scan')]))
    return nodes


def fallback_imu_nodes(s):
    """Tính hướng từ IMU (Madgwick) và dựng khung ổn định từ IMU (imu_to_tf)."""
    nodes = []
    if s.imu_filter:
        nodes.append(Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node', output='screen',
            parameters=[{'use_sim_time': s.use_sim_time, 'use_mag': False, 'publish_tf': False, 'world_frame': 'enu'}],
            remappings=[('imu/data_raw', s.imu_raw_topic), ('imu/data', s.imu_topic)]))
    if s.imu_used and not s.lio:         # có FAST-LIO thì sửa méo theo khung của nó, không cần khung từ IMU
        nodes.append(Node(
            package='rtabmap_util', executable='imu_to_tf', output='screen',
            parameters=[{'use_sim_time': s.use_sim_time,
                         'fixed_frame_id': s.fixed_frame,
                         'base_frame_id': s.base,
                         'wait_for_transform_duration': 0.001}],
            remappings=[('imu/data', s.imu_topic)]))
    return nodes


# ===================================================================== Điểm vào
def launch_setup(context: LaunchContext, *args, **kwargs):
    """Đọc cấu hình rồi trả về danh sách node ROS 2 cần chạy. ĐỌC FILE TỪ ĐÂY."""
    cfg, localization = load_config(context)
    s = resolve_settings(context, cfg, localization)

    # Đường chạy chính: 2 LiDAR + IMU → FAST-LIO2 → RTAB-Map → /map, rồi EKF → /odom
    nodes = [rtabmap_node(cfg, s)]
    nodes += sensor_tf_nodes(cfg, s)
    if s.lio:
        nodes += fastlio_nodes(cfg, s)
        nodes += odometry_nodes(cfg, s)

    # Đường dự phòng: cấu hình mặc định không tạo node nào ở đây
    if not s.lio_direct:
        nodes.append(icp_odometry_node(cfg, s))
    nodes += fallback_lidar_nodes(s)
    nodes += fallback_imu_nodes(s)
    return nodes


def generate_launch_description():
    """Điểm vào của ros2 launch: khai báo tham số dòng lệnh (config, localization, database, loop, range_scale_*)."""
    here = os.path.dirname(os.path.abspath(__file__))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(here, '..', 'configs', 'unitree_l2_dual_lidar.yaml'),
                              description='Path of the configuration file'),
        DeclareLaunchArgument('localization', default_value='',
                              description='Override run.localization (true/false). Empty = use the configuration file'),
        DeclareLaunchArgument('database', default_value='',
                              description='Override run.database. Empty = use the configuration file'),
        DeclareLaunchArgument('loop', default_value='',
                              description='Override loop_closure.enabled (on/off). Empty = use the configuration file'),
        DeclareLaunchArgument('range_scale_front', default_value='',
                              description='Override lidar1.range_scale (localization: factor saved with the map). '
                                          'Empty = use the configuration file'),
        DeclareLaunchArgument('range_scale_rear', default_value='',
                              description='Override lidar2.range_scale. Empty = use the configuration file'),
        OpaqueFunction(function=launch_setup),
    ])
