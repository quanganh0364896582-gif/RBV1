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
#    icp_odometry / lidar_deskewing / point_cloud_aggregator của RTAB-Map (cách cũ).
#
#  Thường được src/pipeline/run_pipeline.sh gọi. Chạy tay:
#    ros2 launch launch/slam_localization.launch.py config:=configs/unitree_l2_dual_lidar.yaml \
#        localization:=false database:=/path/to/rtabmap.db [loop:=on|off]
# =====================================================================
import math
import os
import shlex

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


def _static_tf(parent, child, t, use_sim_time):
    """Node tf2_ros phát TF tĩnh parent → child từ {x, y, z, roll, pitch, yaw} (vị trí lắp cảm biến)."""
    return Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--x', str(t['x']), '--y', str(t['y']), '--z', str(t['z']),
                   '--roll', str(t['roll']), '--pitch', str(t['pitch']), '--yaw', str(t['yaw']),
                   '--frame-id', parent, '--child-frame-id', child])


def _odometry_nodes(cfg, LIO, odom_topic, base, map_frame, imu_topic, use_sim_time):
    """fastlio_odom_relay.py + robot_localization ekf_node phát /odom (thông số EKF ở mục odom_ekf: của cấu hình)."""
    try:
        get_package_prefix('robot_localization')
    except Exception:
        raise RuntimeError('robot_localization is not installed (needed for /odom): '
                           'sudo apt install ros-jazzy-robot-localization')
    E = dict(cfg.get('odom_ekf') or {})
    world = map_frame if _bool(LIO.get('odom_in_map_frame', False)) else LIO.get('odom_frame', 'camera_init')
    relay_topic = HIDDEN_NS + 'odom_ekf/input'
    ekf_params = {
        'use_sim_time': use_sim_time,
        'frequency': float(E.pop('frequency', 25.0)),
        'two_d_mode': True,
        'publish_tf': False,                    # TF do FAST-LIO2 + RTAB-Map phát
        'map_frame': map_frame,
        'odom_frame': 'odom_ekf_unused',        # không phát TF nên tên này không dùng tới
        'base_link_frame': base,
        'world_frame': world,
        # odom0: vị trí FAST-LIO2 đã ở khung base_link (khung gốc camera_init); EKF tự đổi sang world_frame bằng TF
        'odom0': relay_topic,
        #               x     y     z      roll   pitch  yaw   vx     vy     vz     vr     vp     vyaw   ax     ay     az
        'odom0_config': [True, True, False, False, False, True, False, False, False, False, False, False, False, False, False],
        'odom0_differential': False,
        'odom0_queue_size': 20,
        'imu0': imu_topic,                      # chỉ con quay trục z (IMU HWT905 không có hướng)
        'imu0_config': [False] * 11 + [True] + [False] * 3,
        'imu0_differential': False,
        'imu0_remove_gravitational_acceleration': False,
        'imu0_queue_size': 50,
    }
    ekf_params.update(E)                        # khoá khác trong odom_ekf: ghi đè / thêm tham số ekf_node
    v6 = lambda t: [float(t[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
    relay = ExecuteProcess(
        cmd=['python3', os.path.join(NODES_DIR, 'fastlio_odom_relay.py'), '--ros-args',
             '-p', 'use_sim_time:=%s' % str(use_sim_time).lower(),
             '-p', 'input:=/Odometry', '-p', 'output:=%s' % relay_topic,
             '-p', 'base_frame:=%s' % base, '-p', 'body_to_base:=%s' % v6(LIO['tf_body_to_base'])],
        output='screen')
    ekf = Node(package='robot_localization', executable='ekf_node', name='odom_ekf', output='screen',
               parameters=[ekf_params],
               remappings=[('odometry/filtered', odom_topic),
                           ('diagnostics', HIDDEN_NS + 'odom_ekf/diagnostics'),
                           ('set_pose', HIDDEN_NS + 'odom_ekf/set_pose')])
    return [relay, ekf]


def _local_map_nodes(cfg, LIO, enabled_mode, fastlio_cloud, cloud_topic, map_frame, base, use_sim_time, nodes_dir):
    """local_map_publisher.py (bản đồ cục bộ ô 1 cm khi motion planning yêu cầu); [] nếu tắt / không đủ điều kiện."""
    LM = cfg.get('local_map') or {}
    if not enabled_mode or not _bool(LM.get('enabled', False)):
        return []
    if not fastlio_cloud:
        print('[slam_localization] NOTE: local_map needs the FAST-LIO2 point cloud (lio.use_fastlio_cloud + '
              'lightweight patch) -> /local_map disabled')
        return []
    params = {'release_topic': '/local_map_release', 'release_field': 'local_map', 'out_topic': '/local_map',
              'resolution': 0.01, 'size': 5.0, 'center_offset': 0.0, 'z_min': -0.05, 'z_max': 1.5,
              'keep_time': 1.0, 'rate': 12.0, 'min_hits': 1}
    params.update({k: v for k, v in LM.items() if k not in ('enabled', 'source')})
    params.update({'cloud_topic': cloud_topic, 'map_frame': map_frame,
                   'odom_frame': LIO.get('odom_frame', 'camera_init'), 'base_frame': base})
    args = ['python3', os.path.join(nodes_dir, 'local_map_publisher.py'), '--ros-args',
            '-p', 'use_sim_time:=%s' % str(use_sim_time).lower()]
    for k, v in params.items():
        args += ['-p', '%s:=%s' % (k, str(v).lower() if isinstance(v, bool) else v)]
    src = str(LM.get('source', '') or '').strip()
    if src:   # workspace chứa kiểu bản tin /local_map_release (chạy tay, không qua run_on_command.py --source)
        args = ['bash', '-c', 'source %s && exec %s' % (shlex.quote(os.path.expanduser(src)),
                                                       ' '.join(shlex.quote(a) for a in args))]
    print('[slam_localization] local map: %s -> %s (%.0f cm cells, %.1f m square, center %+.1f m along robot)'
          % (params['release_topic'], params['out_topic'], float(params['resolution']) * 100,
             float(params['size']), float(params['center_offset'])))
    return [ExecuteProcess(cmd=args, output='screen')]


def launch_setup(context: LaunchContext, *args, **kwargs):
    """Đọc file cấu hình rồi tạo danh sách node ROS 2 (FAST-LIO2, RTAB-Map, ghép LiDAR, /odom, TF tĩnh...)."""
    cfg_path = LaunchConfiguration('config').perform(context)
    with open(cfg_path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    run = cfg['run']
    # Ghi đè từ dòng lệnh (nếu có)
    loc_arg = LaunchConfiguration('localization').perform(context)
    localization = _bool(loc_arg) if loc_arg != '' else _bool(run['localization'])
    # (2026-10-22) mục localization_lite: robot CHỈ định vị (bản đồ vẽ ở máy khác bằng cấu hình đầy đủ, không cần kịp
    #   thời gian thực) → khi ĐỊNH VỊ, các khoá trong mục này GHI ĐÈ lên phần chung (FAST-LIO thưa hơn, RTAB-Map khớp
    #   nhẹ hơn...). Vẽ bản đồ không bị ảnh hưởng. localization_lite.enabled: false = định vị dùng y hệt cấu hình vẽ.
    lite = cfg.get('localization_lite') or {}
    if localization and _bool(lite.get('enabled', False)):
        overrides = {k: v for k, v in lite.items() if k != 'enabled'}
        _merge_into(cfg, overrides)
        print('[slam_localization] localization_lite: ' + ' '.join(_flat_names(overrides)))
    db_arg = LaunchConfiguration('database').perform(context)
    database = os.path.abspath(db_arg if db_arg != '' else run['database'])
    use_sim_time = run.get('source', 'live') == 'bag'

    frames = cfg['frames']
    base = frames['base']
    map_frame, odom_frame = frames.get('map', 'map'), frames.get('odom', 'odom')

    # LiDAR 1: cách viết mới = mục lidar1 riêng (topic, frame, tf_base_to_lidar1, như mục lidar2);
    #          cách viết cũ (cấu hình M2DGR) = topics.lidar + frames.lidar + tf_base_to_lidar → vẫn đọc được
    L1 = cfg.get('lidar1')
    if L1:
        lidar_topic, lidar_frame, tf_lidar1 = L1['topic'], L1['frame'], L1.get('tf_base_to_lidar1')
    else:
        lidar_topic, lidar_frame, tf_lidar1 = cfg['topics']['lidar'], frames['lidar'], cfg.get('tf_base_to_lidar')
    imu_topic = cfg['topics'].get('imu') or ''
    imu_used = imu_topic != ''
    # IMU không tự tính hướng (orientation luôn 0,0,0,1) → bật imu_filter_madgwick (GitHub: CCNYRoboticsLab/imu_tools),
    # đúng cách lidar3d.launch.py gốc khuyên. Bộ lọc đọc imu_topic, xuất <imu_topic>/filtered có hướng.
    imu_raw_topic = imu_topic
    imu_filter = imu_used and _bool(cfg['topics'].get('imu_filter', False))
    if imu_filter:
        imu_topic = imu_raw_topic.rstrip('/') + '/filtered'

    L = cfg['lidar']
    voxel_size = float(L['voxel_size'])
    deskewing = _bool(L['deskewing'])
    deskewing_slerp = _bool(L['deskewing_slerp'])
    # (tuỳ chọn) IMU đến trễ (driver gửi theo đợt): chờ TF lâu hơn + hàng đợi dài hơn để KHÔNG bỏ lần quét.
    # Mặc định = bản gốc (0,2 s; hàng đợi 5). Dataset 13/10: IMU trễ tới 2,15 s → thử 2,5 s / 40.
    tf_wait = float(L.get('tf_wait', 0.2))
    scan_queue = int(L.get('scan_queue', 5))
    # chỉ ghi đè hàng đợi khi yaml có khoá scan_queue (không có thì giữ mặc định của từng node)
    queue_params = {'topic_queue_size': scan_queue, 'sync_queue_size': scan_queue} if 'scan_queue' in L else {}

    # FAST-LIO2 làm odometry ngoài – nhánh ROS2 (https://github.com/hku-mars/FAST_LIO, GPL-2.0).
    #   FAST-LIO dùng LiDAR + IMU (CẢ gia tốc kế) → đo được quãng tiến ở hành lang dài, chỗ icp_odometry bị "mù".
    #   Ghép theo cách "odometry ngoài" của ví dụ GitHub rtabmap_demos/launch/husky/husky_slam3d.launch.py: FAST-LIO phát
    #   TF camera_init → body (body = khung IMU); launch thêm TF tĩnh body → base_link. Cây TF (lio.mode truc_tiep):
    #   map → camera_init → body → base_link   (cách cũ lio.mode guess: map → odom_icp → camera_init → body → base_link)
    #   Biến wheel / W dưới đây = "có odometry ngoài" (tên giữ từ ví dụ gốc dùng odom bánh xe).
    LIO = cfg.get('lio') or {}
    lio = _bool(LIO.get('enabled', False))
    W = {'enabled': True, 'frame': LIO.get('odom_frame', 'camera_init')} if lio else {}
    wheel = _bool(W.get('enabled', False))
    wheel_frame = W.get('frame', 'odom')
    if wheel and odom_frame == wheel_frame:
        odom_frame = 'odom_icp'          # icp_odometry không được phát trùng tên frame với bánh xe

    # Giống bản gốc: có IMU thì tạo khung "ổn định" từ IMU để sửa méo LiDAR.
    # Có odometry ngoài thì sửa méo theo khung của nó (biết cả dịch chuyển lẫn góc quay trong lúc quét).
    if wheel:
        fixed_frame_id = wheel_frame
    else:
        fixed_frame_id = base + '_stabilized' if imu_used else ''
    deskew_node = bool(fixed_frame_id) and deskewing
    lidar_topic_deskewed = lidar_topic + '/deskewed' if deskew_node else lidar_topic

    # (tuỳ chọn) LIDAR THỨ 2 – theo ví dụ GitHub rtabmap_examples/launch/lidar3d_assemble_x2.launch.py:
    #   sửa méo từng LiDAR riêng, rồi point_cloud_aggregator ghép 2 đám điểm thành 1 (trong khung base).
    #   ICP và rtabmap dùng đám đã ghép, như khi chỉ có 1 LiDAR.
    L2c = cfg.get('lidar2') or {}
    # Hệ số hiệu chỉnh cự ly (bù bản đồ ngắn khi chạy, đo bằng hàng cột sảnh tầng 1): yaml, tham số launch ghi đè
    _rsf = LaunchConfiguration('range_scale_front').perform(context).strip()
    _rsr = LaunchConfiguration('range_scale_rear').perform(context).strip()
    range_scale_front = float(_rsf) if _rsf else float((cfg.get('lidar1') or {}).get('range_scale', 1.0))
    range_scale_rear = float(_rsr) if _rsr else float(L2c.get('range_scale', 1.0))
    lidar2 = _bool(L2c.get('enabled', False))
    if lidar2:
        lidar2_topic = L2c['topic']
        lidar2_topic_deskewed = lidar2_topic + '/deskewed' if deskew_node else lidar2_topic
        scan_topic = '/lidar_combined'
    else:
        scan_topic = lidar_topic_deskewed

    # lio.mode: direct → RTAB-Map dùng THẲNG odometry của FAST-LIO qua TF (camera_init → base_link), không chạy
    # icp_odometry (khâu ICP này "mù" ở hành lang dài). Mặc định (guess): FAST-LIO chỉ làm điểm đoán cho icp_odometry.
    lio_direct = lio and str(LIO.get('mode', 'guess')).lower() == 'direct'
    # (2026-10-22) lio.use_fastlio_cloud: true → RTAB-Map nhận THẲNG đám điểm FAST-LIO đã sửa méo bằng IMU
    #   (/cloud_registered_body, khung body, 2 LiDAR đã ghép) → BỎ 2 lidar_deskewing + point_cloud_aggregator: làm trùng việc
    #   sửa méo, aggregator hay tự sập, và chờ TF FAST-LIO tới tf_wait giây rồi dồn hàng (gốc lỗi mất /map trên robot 21/10).
    #   Đám điểm ra CÙNG LÚC với vị trí FAST-LIO (cùng giờ) → RTAB-Map không phải chờ TF. Cần FAST-LIO đã vá nhẹ
    #   (scripts/fastlio_patches/patch_lightweight.py: chỉ x y z intensity – bản gốc kèm pháp tuyến giả = 0); chưa vá thì tự dùng cách cũ.
    fastlio_cloud = lio_direct and _bool(LIO.get('use_fastlio_cloud', False))
    if fastlio_cloud and not _fastlio_has_lightweight_patch():
        print('[slam_localization] NOTE: lio.use_fastlio_cloud is true but FAST-LIO on this machine lacks the '
              'lightweight patch (no publish.vkist_body_xyzi parameter) -> falling back to lidar_deskewing + '
              'point_cloud_aggregator. Reinstall once: bash scripts/install_fastlio.sh')
        fastlio_cloud = False
    if fastlio_cloud:
        scan_topic = HIDDEN_NS + 'fastlio/cloud_registered_body'
        deskew_node = False
    # (2026-10-22) lio direct: KHÔNG node nào cần IMU đã lọc hướng – FAST-LIO dùng IMU thô; RTAB-Map ép 2D
    #   (Reg/Force3DoF) nên bỏ qua hướng IMU (Rtabmap.cpp: nhánh isSlam2d đứng trước nhánh trọng lực) → không bật Madgwick,
    #   RTAB-Map không nghe IMU. lio.rtabmap_use_imu: true = như cũ.
    rtabmap_uses_imu = imu_used and not (lio_direct and not _bool(LIO.get('rtabmap_use_imu', False)))
    if lio_direct and not rtabmap_uses_imu:
        imu_filter = False
        imu_topic = imu_raw_topic
    print('[slam_localization] RTAB-Map LiDAR input: %s | Madgwick filter: %s | RTAB-Map uses IMU: %s'
          % (scan_topic, 'ON' if imu_filter else 'off', 'yes' if rtabmap_uses_imu else 'no'))

    max_correspondence_distance = voxel_size * 10.0  # quy tắc của bản gốc

    shared_parameters = {
        'use_sim_time': use_sim_time,
        'frame_id': base,
        'qos': 1,
        'approx_sync': False,
        'wait_for_transform': tf_wait,
        # --- tham số ICP: giữ nguyên bản gốc ---
        'Icp/PointToPlane': 'true',
        'Icp/Iterations': '10',
        'Icp/VoxelSize': str(voxel_size),
        'Icp/Epsilon': '0.001',
        'Icp/PointToPlaneK': '20',
        'Icp/PointToPlaneRadius': '0',
        'Icp/MaxTranslation': '3',
        'Icp/MaxCorrespondenceDistance': str(max_correspondence_distance),
        'Icp/Strategy': '1',
        'Icp/OutlierRatio': '0.7',
    }
    if wheel:
        # Giống husky_slam3d.launch.py: robot chạy trên sàn phẳng → chỉ ước lượng x, y, góc quay (3 bậc tự do);
        # một lần khớp ICP không được nhảy quá 1 m so với điểm đoán của odometry ngoài
        shared_parameters['Reg/Force3DoF'] = 'true'
        shared_parameters['Icp/MaxTranslation'] = '1'

    icp_odometry_parameters = {
        'expected_update_rate': float(L['expected_update_rate']),
        'deskewing': (not fixed_frame_id) and deskewing and not lidar2,
        'odom_frame_id': odom_frame,
        'guess_frame_id': fixed_frame_id,
        'deskewing_slerp': deskewing_slerp,
        'Odom/ScanKeyFrameThr': '0.4',
        'OdomF2M/ScanSubtractRadius': str(voxel_size),
        'OdomF2M/ScanMaxSize': '15000',
        'OdomF2M/BundleAdjustment': 'false',
        'Icp/CorrespondenceRatio': '0.01',
    }
    if imu_used:
        icp_odometry_parameters['wait_imu_to_init'] = True
    # (tuỳ chọn) mục icp_odometry trong yaml: ghi đè tham số RIÊNG cho node icp_odometry (vd. hành lang dài:
    # Icp/PointToPlaneMinComplexity, Reg/Force3DoF...). Mục rtabmap trong yaml chỉ vào node rtabmap.
    icp_odometry_parameters.update({k: str(v) for k, v in (cfg.get('icp_odometry') or {}).items()})
    icp_odometry_parameters.update(queue_params)

    rtabmap_parameters = {
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_odom_info': True,
        'subscribe_scan_cloud': True,
        'map_frame_id': map_frame,
        'odom_sensor_sync': True,
        'database_path': database,
        'RGBD/ProximityMaxGraphDepth': '0',
        'RGBD/ProximityPathMaxNeighbors': '1',
        'RGBD/AngularUpdate': '0.05',
        'RGBD/LinearUpdate': '0.05',
        'Mem/NotLinkedNodesKept': 'false',
        'Mem/STMSize': '30',
        'Reg/Strategy': '1',
        'Icp/CorrespondenceRatio': str(L['min_loop_closure_overlap']),
    }
    if lio_direct:     # (lio_direct tính ở trên, cạnh lựa chọn nguồn LiDAR cho RTAB-Map)
        rtabmap_parameters.update({'subscribe_odom_info': False, 'odom_frame_id': W['frame']})
    # Tham số bản đồ 2D (Grid/*, RGBD/CreateOccupancyGrid...) lấy thẳng từ file cấu hình (mục rtabmap)
    # Khoá có "/" (Grid/..., RGBD/...) là tham số thư viện RTAB-Map → chuỗi; khoá không có "/" là tham số ROS của
    # node (vd odom_tf_angular_variance) → giữ nguyên kiểu số/bool.
    rtabmap_parameters.update({k: (str(v) if '/' in k else v) for k, v in cfg.get('rtabmap', {}).items()})

    # (tuỳ chọn) loop_closure.enabled: CÔNG TẮC loop closure khi VẼ BẢN ĐỒ (đo trên dataset 13/10, 2026-10-14):
    #   off (false) – tắt loop: vị trí = odometry (FAST-LIO). Tốt nhất khi odometry đã đúng và lượt ngắn (LIO67: ±0,25°)
    #   on (true)   – bật loop CHẶT: dự phòng cho lượt dài/khu rộng, odometry trôi tích luỹ (LIO70: lệch thêm ≤0,8°)
    #   Cả hai: loại nối vòng làm đồ thị sai nhiều (RGBD/OptimizeMaxError, xem dưới).
    #   RGBD/OptimizeMaxError (loại cả đợt nối vòng nếu sau tối ưu có cạnh sai quá N lần độ lệch chuẩn):
    #     vẽ bản đồ 2,5 (05/12/2026, cùng range_scale 1.018 + ProximityPathMaxNeighbors 5: khi quay lại hành lang dài
    #     đã trôi 0,5–0,9 m, ngưỡng 2 loại hết các mối nối MỚI đúng → trượt 0,72 m; 2,5 sửa còn 0,02 m, không hại lượt tốt;
    #     3 lại tệ hơn. Trước đó 02/12: 2 thay 1), định vị giữ 1 (đã thử nhiều trên robot).
    #   Ghi đè lúc chạy: ros2 launch ... loop:=on   (src/pipeline/run_pipeline.sh: LOOP=on)
    #   Định vị (localization) KHÔNG áp 'off': RTAB-Map cần dò chỗ cũ để bám bản đồ.
    loop_arg = LaunchConfiguration('loop').perform(context).strip().lower()
    loop_cfg = cfg.get('loop_closure') or {}
    if loop_arg:
        loop_mode = loop_arg
    elif 'enabled' in loop_cfg:
        loop_mode = 'on' if _bool(loop_cfg['enabled']) else 'off'
    else:
        loop_mode = ''
    if loop_mode not in ('', 'on', 'off'):
        raise RuntimeError("launch argument loop must be 'on' or 'off', not '%s'" % loop_mode)
    if loop_mode:
        rtabmap_parameters.update({'RGBD/LoopClosureIdentityGuess': 'false',
                                   'RGBD/OptimizeMaxError': '1' if localization else '2.5'})
        if loop_mode == 'on':
            rtabmap_parameters['odom_tf_angular_variance'] = 0.0001   # tin góc FAST-LIO hơn → loop khó bẻ góc phòng
        elif not localization:
            rtabmap_parameters.update({'RGBD/ProximityBySpace': 'false', 'Rtabmap/LoopThr': '1'})
    if localization:
        # RTAB-Map tự nạp tham số LƯU TRONG .db cho khoá nào không đặt qua ROS → bản đồ vẽ với 'off' sẽ kéo theo
        # ProximityBySpace false + LoopThr 1 vào định vị (không dò chỗ cũ → không sửa được vị trí khai sai, thử 15/10).
        # Đặt TƯỜNG MINH về mặc định của RTAB-Map (yaml mục rtabmap: ghi khác thì theo yaml).
        rtabmap_parameters.setdefault('RGBD/ProximityBySpace', 'true')
        rtabmap_parameters.setdefault('Rtabmap/LoopThr', '0.11')

    arguments = []
    if localization:
        rtabmap_parameters['Mem/IncrementalMemory'] = 'False'
        rtabmap_parameters['Mem/InitWMWithAllNodes'] = 'True'
        p = cfg.get('initial_pose') or {}
        if p:
            # định dạng RTAB-Map: "x y z roll pitch yaw"
            rtabmap_parameters['initial_pose'] = '%f %f 0 0 0 %f' % (
                float(p.get('x', 0)), float(p.get('y', 0)), float(p.get('yaw', 0)))
    else:
        arguments.append('-d')  # SLAM: xoá database cũ, vẽ bản đồ mới

    # 'scan' (LiDAR 2D) đổi sang tên giả: robot có thể đặt tên đám mây 3D là /scan, tránh nghe trùng
    # tên "không dùng" đặt dưới /_vkist/ (ẩn khỏi ros2 topic list, như các topic rỗng khác)
    remappings = [('odom', 'icp_odom'), ('imu', imu_topic if rtabmap_uses_imu else HIDDEN_NS + 'rtabmap/imu_not_used'),
                  ('scan', 'scan_2d_not_used')]
    # Định vị do run_on_command.py bật (mode AUTO): chính chương trình nghe lệnh phát /map từ map.pgm (phát lại mỗi
    # khi có bên nghe mới, kể cả rosbridge nghe kiểu VOLATILE) → /map của RTAB-Map đổi sang tên ẩn, tránh 2 bên cùng
    # phát /map. Chạy run_localization.py bằng tay thì không có biến này → như cũ.
    map_remap = []
    if localization and os.environ.get('VKIST_HIDE_RTABMAP_MAP', '') == '1':
        map_remap = [('map', HIDDEN_NS + 'rtabmap/map')]
        print('[slam_localization] /map is published by the command listener (map.pgm); RTAB-Map /map -> %srtabmap/map'
              % HIDDEN_NS)

    nodes = [
        Node(package='rtabmap_odom', executable='icp_odometry', output='screen',
             parameters=[shared_parameters, icp_odometry_parameters],
             remappings=remappings + [('scan_cloud', scan_topic)]),
        Node(package='rtabmap_slam', executable='rtabmap', output='screen',
             parameters=[shared_parameters, rtabmap_parameters],
             remappings=remappings + [('scan_cloud', scan_topic)] + _hide_topics('rtabmap', RTABMAP_UNUSED_TOPICS)
             + map_remap,
             arguments=arguments),
    ]
    if lio_direct:
        nodes.pop(0)                     # bỏ icp_odometry

    publish_static_tf = _bool(frames.get('publish_static_tf', False))
    if publish_static_tf:
        nodes.append(_static_tf(base, lidar_frame, tf_lidar1, use_sim_time))
        if lidar2 and L2c.get('tf_base_to_lidar2'):
            nodes.append(_static_tf(base, L2c['frame'], L2c['tf_base_to_lidar2'], use_sim_time))
        # vị trí lắp IMU (frames.tf_base_to_imu) – chỉ khi không khai kiểu cũ tf_lidar_to_imu (tránh imu có 2 frame cha)
        if frames.get('tf_base_to_imu') and frames.get('imu') and not cfg.get('tf_lidar_to_imu'):
            nodes.append(_static_tf(base, frames['imu'], frames['tf_base_to_imu'], use_sim_time))

    if lidar2 and not fastlio_cloud:
        # respawn: bản apt của point_cloud_aggregator tự chết (segfault) khi ~5 s không có dữ liệu
        # (đã thử 2026-10-13) → LiDAR khởi động chậm/ngắt quãng thì launch tự bật lại node này
        nodes.append(Node(
            package='rtabmap_util', executable='point_cloud_aggregator', output='screen',
            respawn=True, respawn_delay=1.0,
            parameters=[{'use_sim_time': use_sim_time, 'approx_sync': True, 'count': 2,
                         'frame_id': base, 'fixed_frame_id': fixed_frame_id, 'wait_for_transform': tf_wait,
                         **queue_params}],
            remappings=[('cloud1', lidar_topic_deskewed), ('cloud2', lidar2_topic_deskewed),
                        ('combined_cloud', scan_topic)]))

    if imu_filter:
        nodes.append(Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'use_mag': False, 'publish_tf': False, 'world_frame': 'enu'}],
            remappings=[('imu/data_raw', imu_raw_topic), ('imu/data', imu_topic)]))

    # (tuỳ chọn) IMU nằm trong LiDAR, khác frame (vd. Unitree L2: unilidar_lidar → unilidar_imu)
    t = cfg.get('tf_lidar_to_imu')
    if t and frames.get('imu'):
        nodes.append(_static_tf(lidar_frame, frames['imu'], t, use_sim_time))

    if imu_used and not wheel:      # có odometry ngoài thì sửa méo theo khung của nó, không cần khung IMU
        nodes.append(Node(
            package='rtabmap_util', executable='imu_to_tf', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'fixed_frame_id': fixed_frame_id,
                         'base_frame_id': base,
                         'wait_for_transform_duration': 0.001}],
            remappings=[('imu/data', imu_topic)]))

    if deskew_node:
        for name, topic in [('lidar_deskewing', lidar_topic)] + ([('lidar2_deskewing', lidar2_topic)] if lidar2 else []):
            nodes.append(Node(
                package='rtabmap_util', executable='lidar_deskewing', name=name, output='screen',
                parameters=[{'use_sim_time': use_sim_time,
                             'fixed_frame_id': fixed_frame_id,
                             'wait_for_transform': tf_wait,
                             'queue_size': scan_queue,
                             'slerp': deskewing_slerp}],
                # input_scan (LiDAR 2D, không dùng) → tên ẩn; đầu ra của nó tự thành …/input_scan/deskewed (cũng ẩn)
                remappings=[('input_cloud', topic), ('input_scan', HIDDEN_NS + name + '/input_scan')]))

    if lio:
        # Thông số FAST-LIO: (a) GỘP trong file cấu hình chính, mục lio.fastlio (2026-10-16, 1 file yaml duy nhất):
        #   tên topic IMU/LiDAR tự lấy từ topics.imu / lidar1.topic, vị trí LiDAR trong khung IMU (extrinsic_T/R)
        #   tự tính = tf_body_to_base ∘ lidar1.tf_base_to_lidar1 – ghi rõ trong lio.fastlio thì theo số ghi rõ;
        #   (b) file riêng lio.config (cách cũ, các cấu hình thử nghiệm) – giữ nguyên số trong file.
        lio_params = {'use_sim_time': use_sim_time}
        if isinstance(LIO.get('fastlio'), dict):
            lio_files = []
            fl = _flatten_params(LIO['fastlio'])
            for key, compiled in FASTLIO_PARAM_ALIASES.items():     # tên tiếng Anh trong yaml → tên đã biên dịch
                if key in fl:
                    fl[compiled] = fl.pop(key)
            fl.setdefault('common.imu_topic', imu_raw_topic)
            fl.setdefault('common.lid_topic', lidar_topic)
            if 'mapping.extrinsic_T' not in fl or 'mapping.extrinsic_R' not in fl:
                Rb, tb = _rpy(LIO['tf_body_to_base'])        # base trong khung body (= khung IMU)
                Rl, tl = _rpy(tf_lidar1)                      # LiDAR trước trong khung base
                R = [[sum(Rb[i][k] * Rl[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
                t = [sum(Rb[i][k] * tl[k] for k in range(3)) + tb[i] for i in range(3)]
                fl.setdefault('mapping.extrinsic_T', [round(v, 4) + 0.0 for v in t])
                fl.setdefault('mapping.extrinsic_R', [round(v, 4) + 0.0 for row in R for v in row])
            lio_params.update(fl)
        else:
            lio_cfg = str(LIO['config'])
            if not os.path.isabs(lio_cfg):
                for base_dir in (os.path.dirname(os.path.abspath(cfg_path)),
                                 os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'configs')):
                    if os.path.exists(os.path.join(base_dir, lio_cfg)):
                        lio_cfg = os.path.join(base_dir, lio_cfg)
                        break
            lio_files = [lio_cfg]
        # lio.dual_lidar: true → ghép LiDAR sau vào khung LiDAR trước (giữ thời gian từng điểm) rồi mới đưa FAST-LIO
        if _bool(LIO.get('dual_lidar', False)) and lidar2:
            v6 = lambda t: [float(t[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
            nodes.append(ExecuteProcess(
                cmd=['python3', os.path.join(NODES_DIR, 'dual_lidar_merger.py'), '--ros-args',
                     '-p', 'use_sim_time:=%s' % str(use_sim_time).lower(),
                     '-p', 'front_topic:=%s' % lidar_topic, '-p', 'rear_topic:=%s' % lidar2_topic,
                     '-p', 'out_topic:=/lidar_lio/points',
                     '-p', 'tf_front:=%s' % v6(tf_lidar1), '-p', 'tf_rear:=%s' % v6(L2c['tf_base_to_lidar2']),
                     # hệ số hiệu chỉnh cự ly từng LiDAR (yaml lidar1/lidar2.range_scale, mặc định 1.0;
                     # tham số launch range_scale_front/rear ghi đè – định vị dùng hệ số đã lưu cùng bản đồ)
                     '-p', 'range_scale_front:=%s' % range_scale_front, '-p', 'range_scale_rear:=%s' % range_scale_rear],
                output='screen'))
            lio_params['common.lid_topic'] = '/lidar_lio/points'
        if fastlio_cloud:   # FAST-LIO phát đám điểm đã sửa méo (chỉ x y z intensity) cho RTAB-Map, không phát mây khung thế giới
            lio_params.update({'publish.scan_publish_en': True, 'publish.scan_bodyframe_pub_en': True,
                               'publish.dense_publish_en': False, 'publish.vkist_body_xyzi': True})
        # (2026-10-22) lio.omp_wait_policy: passive → 3 luồng song song (OpenMP) của FAST-LIO NGỦ khi chờ việc thay vì
        #   quay vòng giữ chỗ (mặc định của thư viện) → bớt CPU khi máy bận/ít nhân. '' = như cũ
        omp = str(LIO.get('omp_wait_policy', '') or '').strip()
        nodes.append(Node(package='fast_lio', executable='fastlio_mapping', output='screen',
                          parameters=lio_files + [lio_params],
                          remappings=_hide_topics('fastlio', FASTLIO_UNUSED_TOPICS),     # chỉ /Odometry + TF (+ mây cho RTAB-Map)
                          additional_env={'OMP_WAIT_POLICY': omp.upper()} if omp else None))
        if lio_files == []:
            print('[slam_localization] FAST-LIO: imu_topic=%s lid_topic=%s extrinsic_T=%s extrinsic_R=%s'
                  % (lio_params['common.imu_topic'], lio_params['common.lid_topic'],
                     lio_params['mapping.extrinsic_T'], lio_params['mapping.extrinsic_R']))
        nodes.append(_static_tf(LIO.get('body_frame', 'body'), base, LIO['tf_body_to_base'], use_sim_time))
        # /odom cho planner: robot_localization ekf_node ghép vị trí FAST-LIO2 (đã đổi body → base_link bằng
        #   fastlio_odom_relay.py) với con quay IMU, phát lio.odom_topic đều odom_ekf.frequency Hz ('' = không phát).
        #   lio.odom_in_map_frame: true → /odom ở khung map (đã cộng phần định vị của RTAB-Map qua TF map → camera_init).
        odom_topic = LIO.get('odom_topic', '/odom')
        if odom_topic:
            nodes += _odometry_nodes(cfg, LIO, odom_topic, base, map_frame, imu_raw_topic, use_sim_time)

    # (2026-12-18) /local_map: bản đồ cục bộ ô 1 cm quanh robot, phát khi motion planning gửi /local_map_release = 1
    #   (căn robot lùi vào kệ), tắt khi = 0. Chỉ khi ĐỊNH VỊ; dữ liệu = đám điểm FAST-LIO2 đang quét (cần
    #   lio.use_fastlio_cloud). Thông số ở mục local_map: của cấu hình. /map, /odom không đổi.
    nodes += _local_map_nodes(cfg, LIO, localization and lio, fastlio_cloud, scan_topic, map_frame, base,
                              use_sim_time, NODES_DIR)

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
