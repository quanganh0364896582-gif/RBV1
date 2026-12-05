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
#        localization:=false database:=/duong/dan/rtabmap.db [che_do_loop:=bat|tat]
# =====================================================================
import math
import os

import yaml
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

AN = '/_vkist/'
NODES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'nodes')   # node Python của gói
RTABMAP_TOPIC_PHU = [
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
FASTLIO_TOPIC_PHU = ['cloud_registered', 'cloud_registered_body', 'cloud_effected', 'Laser_map', 'path']


def _hide_topics(ten_node, ds):
    """Remap: mỗi topic phụ /<tên> → /_vkist/<ten_node>/<tên> (ẩn khỏi ros2 topic list)."""
    ra = []
    for t in ds:
        duoi = t[len(ten_node) + 1:] if t.startswith(ten_node + '/') else t     # /rtabmap/x → /_vkist/rtabmap/x
        ra.append(('/' + t, AN + ten_node + '/' + duoi))
    return ra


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


def _flatten_params(d, truoc=''):
    """{'common': {'time_sync_en': False}} → {'common.time_sync_en': False} (tên tham số ROS của FAST-LIO)."""
    ra = {}
    for k, v in d.items():
        if isinstance(v, dict):
            ra.update(_flatten_params(v, truoc + k + '.'))
        else:
            ra[truoc + k] = [float(x) for x in v] if isinstance(v, list) else v
    return ra


def _merge_into(goc, them):
    """Ghi đè đệ quy (chỉ các khoá có trong 'them'): mục dinh_vi_nhe → phần chung của yaml."""
    for k, v in them.items():
        if isinstance(v, dict) and isinstance(goc.get(k), dict):
            _merge_into(goc[k], v)
        else:
            goc[k] = v


def _flat_names(d, truoc=''):
    """Liệt kê tên khoá lồng nhau để in ra: {'lio': {'fastlio': {'max_iteration': 3}}} → ['lio.fastlio.max_iteration=3']."""
    ra = []
    for k, v in d.items():
        ra += _flat_names(v, truoc + k + '.') if isinstance(v, dict) else ['%s%s=%s' % (truoc, k, v)]
    return ra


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
        raise RuntimeError('chưa cài robot_localization (phát /odom): sudo apt install ros-jazzy-robot-localization')
    E = dict(cfg.get('odom_ekf') or {})
    world = map_frame if _bool(LIO.get('odom_tren_ban_do', False)) else LIO.get('odom_frame', 'camera_init')
    relay_topic = AN + 'odom_ekf/input'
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
                           ('diagnostics', AN + 'odom_ekf/diagnostics'),
                           ('set_pose', AN + 'odom_ekf/set_pose')])
    return [relay, ekf]


def launch_setup(context: LaunchContext, *args, **kwargs):
    """Đọc file cấu hình rồi tạo danh sách node ROS 2 (FAST-LIO2, RTAB-Map, ghép LiDAR, /odom, TF tĩnh...)."""
    cfg_path = LaunchConfiguration('config').perform(context)
    with open(cfg_path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    run = cfg['run']
    # Ghi đè từ dòng lệnh (nếu có)
    loc_arg = LaunchConfiguration('localization').perform(context)
    localization = _bool(loc_arg) if loc_arg != '' else _bool(run['localization'])
    # (2026-10-22) mục dinh_vi_nhe: robot CHỈ định vị (bản đồ vẽ ở máy khác bằng cấu hình đầy đủ, không cần kịp thời gian
    #   thực) → khi ĐỊNH VỊ, các khoá trong mục này GHI ĐÈ lên phần chung (FAST-LIO thưa hơn, RTAB-Map khớp nhẹ hơn...).
    #   Vẽ bản đồ không bị ảnh hưởng. dinh_vi_nhe.bat: false = định vị dùng y hệt cấu hình vẽ bản đồ.
    nhe = cfg.get('dinh_vi_nhe') or {}
    if localization and _bool(nhe.get('bat', False)):
        them = {k: v for k, v in nhe.items() if k != 'bat'}
        _merge_into(cfg, them)
        print('[slam_localization] dinh_vi_nhe (định vị nhẹ): ' + ' '.join(_flat_names(them)))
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
    #   map → camera_init → body → base_link   (cách cũ lio.mode goi_y: map → odom_icp → camera_init → body → base_link)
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

    # lio.mode: truc_tiep → RTAB-Map dùng THẲNG odometry của FAST-LIO qua TF (camera_init → base_link), không chạy
    # icp_odometry (khâu ICP này "mù" ở hành lang dài). Mặc định (goi_y): FAST-LIO chỉ làm điểm đoán cho icp_odometry.
    lio_truc_tiep = lio and str(LIO.get('mode', 'goi_y')).lower() in ('truc_tiep', 'direct')
    # (2026-10-22) lio.may_diem_fastlio: true → RTAB-Map nhận THẲNG đám điểm FAST-LIO đã sửa méo bằng IMU
    #   (/cloud_registered_body, khung body, 2 LiDAR đã ghép) → BỎ 2 lidar_deskewing + point_cloud_aggregator: làm trùng việc
    #   sửa méo, aggregator hay tự sập, và chờ TF FAST-LIO tới tf_wait giây rồi dồn hàng (gốc lỗi mất /map trên robot 21/10).
    #   Đám điểm ra CÙNG LÚC với vị trí FAST-LIO (cùng giờ) → RTAB-Map không phải chờ TF. Cần FAST-LIO đã vá nhẹ
    #   (scripts/fastlio_patches/patch_lightweight.py: chỉ x y z intensity – bản gốc kèm pháp tuyến giả = 0); chưa vá thì tự dùng cách cũ.
    may_diem = lio_truc_tiep and _bool(LIO.get('may_diem_fastlio', False))
    if may_diem and not _fastlio_has_lightweight_patch():
        print('[slam_localization] CHÚ Ý: lio.may_diem_fastlio: true nhưng FAST-LIO trên máy CHƯA vá nhẹ (thiếu tham số '
              'publish.vkist_body_xyzi) → dùng cách cũ (lidar_deskewing + point_cloud_aggregator). '
              'Cài lại 1 lần: bash scripts/install_fastlio.sh')
        may_diem = False
    if may_diem:
        scan_topic = AN + 'fastlio/cloud_registered_body'
        deskew_node = False
    # (2026-10-22) lio truc_tiep: KHÔNG node nào cần IMU đã lọc hướng – FAST-LIO dùng IMU thô; RTAB-Map ép 2D
    #   (Reg/Force3DoF) nên bỏ qua hướng IMU (Rtabmap.cpp: nhánh isSlam2d đứng trước nhánh trọng lực) → không bật Madgwick,
    #   RTAB-Map không nghe IMU. lio.giu_imu_rtabmap: true = như cũ.
    rtabmap_nghe_imu = imu_used and not (lio_truc_tiep and not _bool(LIO.get('giu_imu_rtabmap', False)))
    if lio_truc_tiep and not rtabmap_nghe_imu:
        imu_filter = False
        imu_topic = imu_raw_topic
    print('[slam_localization] RTAB-Map nhận LiDAR từ %s | Madgwick %s | RTAB-Map nghe IMU %s'
          % (scan_topic, 'BẬT' if imu_filter else 'tắt', 'có' if rtabmap_nghe_imu else 'không'))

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
    if lio_truc_tiep:     # (lio_truc_tiep tính ở trên, cạnh lựa chọn nguồn LiDAR cho RTAB-Map)
        rtabmap_parameters.update({'subscribe_odom_info': False, 'odom_frame_id': W['frame']})
    # Tham số bản đồ 2D (Grid/*, RGBD/CreateOccupancyGrid...) lấy thẳng từ file cấu hình (mục rtabmap)
    # Khoá có "/" (Grid/..., RGBD/...) là tham số thư viện RTAB-Map → chuỗi; khoá không có "/" là tham số ROS của
    # node (vd odom_tf_angular_variance) → giữ nguyên kiểu số/bool.
    rtabmap_parameters.update({k: (str(v) if '/' in k else v) for k, v in cfg.get('rtabmap', {}).items()})

    # (tuỳ chọn) loop_closure.che_do: CÔNG TẮC loop closure khi VẼ BẢN ĐỒ (đo trên dataset 13/10, 2026-10-14):
    #   tat – tắt loop: vị trí = odometry (FAST-LIO). Tốt nhất khi odometry đã đúng và lượt ngắn (LIO67: mọi vùng ±0,25°)
    #   bat – bật loop CHẶT: dự phòng cho lượt dài/khu rộng, odometry trôi tích luỹ (LIO70: lệch thêm ≤0,8°)
    #   Cả hai: loại nối vòng làm đồ thị sai nhiều (RGBD/OptimizeMaxError, xem dưới).
    #   RGBD/OptimizeMaxError (loại cả đợt nối vòng nếu sau tối ưu có cạnh sai quá N lần độ lệch chuẩn):
    #     vẽ bản đồ 2,5 (05/12/2026, cùng range_scale 1.018 + ProximityPathMaxNeighbors 5: khi quay lại hành lang dài
    #     đã trôi 0,5–0,9 m, ngưỡng 2 loại hết các mối nối MỚI đúng → trượt 0,72 m; 2,5 sửa còn 0,02 m, không hại lượt tốt;
    #     3 lại tệ hơn. Trước đó 02/12: 2 thay 1), định vị giữ 1 (đã thử nhiều trên robot).
    #   Ghi đè lúc chạy: ros2 launch ... che_do_loop:=bat   (src/pipeline/run_pipeline.sh: LOOP=bat)
    #   Định vị (localization) KHÔNG áp 'tat': RTAB-Map cần dò chỗ cũ để bám bản đồ.
    loop_arg = LaunchConfiguration('che_do_loop').perform(context)
    che_do_loop = str(loop_arg or (cfg.get('loop_closure') or {}).get('che_do', '')).strip().lower()
    if che_do_loop not in ('', 'tat', 'bat'):
        raise RuntimeError("loop_closure.che_do / che_do_loop phải là 'tat' hoặc 'bat', không phải '%s'" % che_do_loop)
    if che_do_loop:
        rtabmap_parameters.update({'RGBD/LoopClosureIdentityGuess': 'false',
                                   'RGBD/OptimizeMaxError': '1' if localization else '2.5'})
        if che_do_loop == 'bat':
            rtabmap_parameters['odom_tf_angular_variance'] = 0.0001   # tin góc FAST-LIO hơn → loop khó bẻ góc phòng
        elif not localization:
            rtabmap_parameters.update({'RGBD/ProximityBySpace': 'false', 'Rtabmap/LoopThr': '1'})
    if localization:
        # RTAB-Map tự nạp tham số LƯU TRONG .db cho khoá nào không đặt qua ROS → bản đồ vẽ với 'tat' sẽ kéo theo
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
    remappings = [('odom', 'icp_odom'), ('imu', imu_topic if rtabmap_nghe_imu else AN + 'rtabmap/imu_not_used'),
                  ('scan', 'scan_2d_not_used')]
    # Định vị do run_on_command.py bật (mode AUTO): chính chương trình nghe lệnh phát /map từ map.pgm (phát lại mỗi
    # khi có bên nghe mới, kể cả rosbridge nghe kiểu VOLATILE) → /map của RTAB-Map đổi sang tên ẩn, tránh 2 bên cùng
    # phát /map. Chạy run_localization.py bằng tay thì không có biến này → như cũ.
    map_remap = []
    if localization and os.environ.get('VKIST_HIDE_RTABMAP_MAP', '') == '1':
        map_remap = [('map', AN + 'rtabmap/map')]
        print('[slam_localization] /map do chương trình nghe lệnh phát (map.pgm); /map của RTAB-Map → %srtabmap/map' % AN)

    nodes = [
        Node(package='rtabmap_odom', executable='icp_odometry', output='screen',
             parameters=[shared_parameters, icp_odometry_parameters],
             remappings=remappings + [('scan_cloud', scan_topic)]),
        Node(package='rtabmap_slam', executable='rtabmap', output='screen',
             parameters=[shared_parameters, rtabmap_parameters],
             remappings=remappings + [('scan_cloud', scan_topic)] + _hide_topics('rtabmap', RTABMAP_TOPIC_PHU)
             + map_remap,
             arguments=arguments),
    ]
    if lio_truc_tiep:
        nodes.pop(0)                     # bỏ icp_odometry

    publish_static_tf = _bool(frames.get('publish_static_tf', False))
    if publish_static_tf:
        nodes.append(_static_tf(base, lidar_frame, tf_lidar1, use_sim_time))
        if lidar2 and L2c.get('tf_base_to_lidar2'):
            nodes.append(_static_tf(base, L2c['frame'], L2c['tf_base_to_lidar2'], use_sim_time))
        # vị trí lắp IMU (frames.tf_base_to_imu) – chỉ khi không khai kiểu cũ tf_lidar_to_imu (tránh imu có 2 frame cha)
        if frames.get('tf_base_to_imu') and frames.get('imu') and not cfg.get('tf_lidar_to_imu'):
            nodes.append(_static_tf(base, frames['imu'], frames['tf_base_to_imu'], use_sim_time))

    if lidar2 and not may_diem:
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
                remappings=[('input_cloud', topic), ('input_scan', AN + name + '/input_scan')]))

    if lio:
        # Thông số FAST-LIO: (a) GỘP trong file cấu hình chính, mục lio.fastlio (2026-10-16, 1 file yaml duy nhất):
        #   tên topic IMU/LiDAR tự lấy từ topics.imu / lidar1.topic, vị trí LiDAR trong khung IMU (extrinsic_T/R)
        #   tự tính = tf_body_to_base ∘ lidar1.tf_base_to_lidar1 – ghi rõ trong lio.fastlio thì theo số ghi rõ;
        #   (b) file riêng lio.config (cách cũ, các cấu hình thử nghiệm) – giữ nguyên số trong file.
        lio_params = {'use_sim_time': use_sim_time}
        if isinstance(LIO.get('fastlio'), dict):
            lio_files = []
            fl = _flatten_params(LIO['fastlio'])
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
        # lio.hai_lidar: true → ghép LiDAR sau vào khung LiDAR trước (giữ thời gian từng điểm) rồi mới đưa FAST-LIO
        if _bool(LIO.get('hai_lidar', False)) and lidar2:
            v6 = lambda t: [float(t[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
            here = os.path.dirname(os.path.abspath(__file__))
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
        if may_diem:   # FAST-LIO phát đám điểm đã sửa méo (chỉ x y z intensity) cho RTAB-Map, không phát mây khung thế giới
            lio_params.update({'publish.scan_publish_en': True, 'publish.scan_bodyframe_pub_en': True,
                               'publish.dense_publish_en': False, 'publish.vkist_body_xyzi': True})
        # (2026-10-22) lio.omp_cho: passive → 3 luồng song song (OpenMP) của FAST-LIO NGỦ khi chờ việc thay vì quay vòng
        #   giữ chỗ (mặc định của thư viện) → bớt CPU khi máy bận/ít nhân. '' = như cũ
        omp = str(LIO.get('omp_cho', '') or '').strip()
        nodes.append(Node(package='fast_lio', executable='fastlio_mapping', output='screen',
                          parameters=lio_files + [lio_params],
                          remappings=_hide_topics('fastlio', FASTLIO_TOPIC_PHU),     # chỉ /Odometry + TF (+ mây cho RTAB-Map)
                          additional_env={'OMP_WAIT_POLICY': omp.upper()} if omp else None))
        if lio_files == []:
            print('[slam_localization] FAST-LIO: imu_topic=%s lid_topic=%s extrinsic_T=%s extrinsic_R=%s'
                  % (lio_params['common.imu_topic'], lio_params['common.lid_topic'],
                     lio_params['mapping.extrinsic_T'], lio_params['mapping.extrinsic_R']))
        nodes.append(_static_tf(LIO.get('body_frame', 'body'), base, LIO['tf_body_to_base'], use_sim_time))
        # /odom cho planner: robot_localization ekf_node ghép vị trí FAST-LIO2 (đã đổi body → base_link bằng
        #   fastlio_odom_relay.py) với con quay IMU, phát lio.odom_topic đều odom_ekf.frequency Hz ('' = không phát).
        #   lio.odom_tren_ban_do: true → /odom ở khung map (đã cộng phần định vị của RTAB-Map qua TF map → camera_init).
        odom_topic = LIO.get('odom_topic', '/odom')
        if odom_topic:
            nodes += _odometry_nodes(cfg, LIO, odom_topic, base, map_frame, imu_raw_topic, use_sim_time)

    return nodes


def generate_launch_description():
    """Điểm vào của ros2 launch: khai báo tham số dòng lệnh (config, localization, database, che_do_loop, range_scale_*)."""
    here = os.path.dirname(os.path.abspath(__file__))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(here, '..', 'configs', 'unitree_l2_dual_lidar.yaml'),
                              description='Đường dẫn file cấu hình'),
        DeclareLaunchArgument('localization', default_value='',
                              description='Ghi đè run.localization (true/false). Để trống = theo file cấu hình'),
        DeclareLaunchArgument('database', default_value='',
                              description='Ghi đè run.database. Để trống = theo file cấu hình'),
        DeclareLaunchArgument('che_do_loop', default_value='',
                              description='Ghi đè loop_closure.che_do (tat/bat). Để trống = theo file cấu hình'),
        DeclareLaunchArgument('range_scale_front', default_value='',
                              description='Ghi đè lidar1.range_scale (định vị: hệ số lưu cùng bản đồ). Để trống = theo file cấu hình'),
        DeclareLaunchArgument('range_scale_rear', default_value='',
                              description='Ghi đè lidar2.range_scale. Để trống = theo file cấu hình'),
        OpaqueFunction(function=launch_setup),
    ])
