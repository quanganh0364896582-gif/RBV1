#!/usr/bin/env python3
"""
RBV1 COMMAND LISTENER – vẽ bản đồ (SLAM) / dừng / ĐỊNH VỊ theo bản tin của HMI trên topic /cmd_in   [tự viết]

Phần điều khiển (giao diện, nút bấm) là của bên điều khiển robot. Chương trình này chỉ NGHE topic /cmd_in:
  mode: SLAM  → vẽ bản đồ, y như gõ  python3 run_mapping.py <tuỳ chọn>
  mode: STOP  → dừng việc đang chạy, y như bấm Ctrl+C MỘT lần:
                  đang vẽ bản đồ → lưu map.pgm/.yaml, rtabmap.db, start_pose.txt rồi tắt
                  đang định vị   → tắt định vị
  mode: AUTO  → ĐỊNH VỊ trên bản đồ, y như gõ  python3 run_localization.py --map <bản đồ> X Y YAW
                  X Y YAW lấy từ trường original_poss (người dùng bấm "vị trí hiện tại" trên bản đồ của HMI,
                  khung map, góc tính từ quaternion). Bản đồ = bản đồ vừa vẽ ở lượt SLAM trước (hoặc --map).
Các giá trị mode khác (MANUAL...): bỏ qua.

Chỉ phản ứng khi mode ĐỔI (HMI có thể phát lặp lại cùng 1 bản tin nhiều lần):
  - SLAM khi đang định vị → tắt định vị rồi vẽ bản đồ MỚI.   AUTO khi đang vẽ → lưu bản đồ rồi định vị trên nó.
  - SLAM / AUTO tới lúc đang lưu sau STOP → chờ lưu xong rồi mới làm.
  - AUTO lặp lại khi đang định vị mà original_poss ĐỔI (người dùng bấm chỗ khác, lệch > 5 cm hoặc > 2°)
    → gửi /initialpose với toạ độ mới (không khởi động lại).
  - AUTO không kèm toạ độ (original_poss trống) → dùng toạ độ gần nhất đã nhận; chưa có thì dùng chỗ xuất phát
    của bản đồ (start_pose.txt) và in CHÚ Ý.
TÊN BẢN ĐỒ MỚI – topic /map_name (std_msgs/String): CHỈ để đặt tên cho lượt SLAM (HMI phát TRƯỚC lệnh SLAM).
  - Tên nhận được dùng cho lệnh SLAM KẾ TIẾP (1 lần); tên tới chậm ≤ 0,5 s sau lệnh vẫn được dùng. AUTO không dùng.
  - SLAM + tên N → vẽ vào ~/RBV1_output/maps/N/ ; đã có thư mục N thì bản cũ được đổi tên thành N_old_<ngày_giờ>
    (không xoá).   SLAM không có tên mới → thư mục đặt theo ngày giờ.
CHỌN BẢN ĐỒ ĐỂ ĐỊNH VỊ – topic /selected_map (std_msgs/String): HMI phát bản đồ người dùng chọn ở chế độ định vị.
  - Nội dung: tên thư mục trong ~/RBV1_output/maps (vd "Phòng_B2"), hoặc đường dẫn đầy đủ tới thư mục đó,
    hoặc vkist_floor2 (bản đồ VKIST trong gói). Thư mục phải có rtabmap.db.
  - Được NHỚ (không mất sau 1 lần): mọi lệnh AUTO sau đó định vị trên bản đồ này. Lượt SLAM mới → bỏ chọn
    (AUTO sau đó dùng bản đồ vừa vẽ, trừ khi HMI chọn lại). Chọn tới chậm ≤ 0,5 s sau lệnh AUTO vẫn được dùng.
  - Chọn lúc KHÔNG chạy gì → phát ngay bản đồ đó lên /map (HMI có bản đồ để bấm "vị trí hiện tại").
  - Chọn bản đồ KHÁC lúc đang định vị → tắt định vị rồi định vị lại trên bản đồ mới, ở chỗ xuất phát của bản đồ
    đó (toạ độ cũ thuộc bản đồ cũ); người dùng bấm lại "vị trí hiện tại" nếu robot đang ở chỗ khác.
  - Không có bản đồ đó → KHÔNG bật định vị (tránh định vị nhầm bản đồ), chờ HMI chọn lại.
    AUTO mà không kèm original_poss → dùng chỗ xuất phát của bản đồ đã chọn.
  - Không ai phát /selected_map → dùng bản đồ vừa vẽ, chưa có thì bản đồ mới nhất.
  Tên được lọc: dấu cách → "_", chỉ giữ chữ, số, "-", "_", ".".
BẢN ĐỒ /map: từ lúc STOP lưu xong bản đồ cho tới khi SLAM mới bắt đầu (gồm cả lúc AUTO đang định vị),
  CHÍNH chương trình này phát bản đồ đã lưu (map.pgm/.yaml) lên /map – nav_msgs/OccupancyGrid khung map,
  RELIABLE + TRANSIENT_LOCAL – để HMI có bản đồ bấm "vị trí hiện tại" và xem robot khi AUTO. Phát lại mỗi khi có bên
  nghe mới (rosbridge nghe trước khi có bên phát sẽ chọn VOLATILE, không nhận bản giữ lại). Khi AUTO, /map của RTAB-Map
  được đổi sang tên ẩn /_vkist/rtabmap/map (tránh 2 bên phát). Khi SLAM: ngừng phát, RTAB-Map tự phát /map ~1 Hz.
  Tuỳ chọn: --map-topic "" = tắt việc này; --map-every N = phát lại mỗi N giây.
Kiểu bản tin của /cmd_in (robot_hmi_msgs/msg/CmdIn của HMI): chương trình tự đọc tên kiểu từ đồ thị ROS rồi nạp,
nên máy phải source workspace có gói tin đó (tuỳ chọn --source <setup.bash>). Dùng trường "mode" và "original_poss".
Mọi lần đổi mode được in ra terminal (kèm giờ).
Ctrl+C trên terminal chương trình này: dừng việc đang chạy như STOP (đang vẽ thì lưu bản đồ), rồi thoát.
"""
import argparse
import datetime
import glob
import math
import os
import shlex
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.dirname(os.path.dirname(HERE))   # thư mục RBV1/
REEXEC_FLAG = 'RBV1_CMD_LISTENER_SOURCED'


def reexec_with_ros(sources):
    """Chưa có rclpy (chưa source ROS 2) hoặc có --source → chạy lại chính mình trong bash đã source các file đó."""
    ros = sorted(glob.glob('/opt/ros/*/setup.bash'))
    lines = ['source %s' % shlex.quote(f) for f in ros[:1] + sources]
    cmd = '; '.join(lines + ['exec %s' % ' '.join(shlex.quote(x) for x in [sys.executable] + sys.argv)])
    env = dict(os.environ, **{REEXEC_FLAG: '1'})
    os.execvpe('bash', ['bash', '-c', cmd], env)


def pre_sources(argv):
    """Đọc các --source <file> trước khi nạp rclpy (cần source xong mới import được kiểu bản tin)."""
    out = []
    for i, x in enumerate(argv):
        if x == '--source' and i + 1 < len(argv):
            out.append(os.path.abspath(os.path.expanduser(argv[i + 1])))
        elif x.startswith('--source='):
            out.append(os.path.abspath(os.path.expanduser(x.split('=', 1)[1])))
    return out


if not os.environ.get(REEXEC_FLAG):
    _src = pre_sources(sys.argv[1:])
    try:
        import rclpy  # noqa: F401
        _have_rclpy = True
    except ImportError:
        _have_rclpy = False
    if _src or not _have_rclpy:
        reexec_with_ros(_src)

import rclpy  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402

sys.path.insert(0, HERE)
import launcher  # noqa: E402

START_WORDS = {'SLAM'}      # mode bật vẽ bản đồ
STOP_WORDS = {'STOP'}       # mode dừng việc đang chạy
LOC_WORDS = {'AUTO'}        # mode bật định vị theo original_poss
NEW_POSE_DIST = 0.05        # AUTO lặp: toạ độ lệch hơn chừng này (m) ...
NEW_POSE_YAW = 2.0          # ... hoặc góc lệch hơn chừng này (độ) → coi là người dùng bấm chỗ mới
KIND_NAME = {'map': 'mapping', 'loc': 'localization'}
NAME_WAIT = 0.5             # lệnh SLAM/AUTO chưa có tên: chờ thêm chừng này (s) phòng khi /map_name tới sau lệnh
BUNDLED_ALIASES = ('vkist_floor2',)   # tên bản đồ VKIST có sẵn trong gói
MAPS_ROOT = os.path.join(launcher.OUTPUT_ROOT, 'maps')


# Đuôi file trong thư mục bản đồ: HMI gửi đường dẫn tới file này thì lấy thư mục chứa nó
MAP_FILE_EXTS = ('.yaml', '.yml', '.pgm', '.png', '.db', '.txt')

def clean_name(raw):
    """Tên bản đồ → tên thư mục an toàn (dấu cách → _, chỉ chữ/số/-/_/.); rỗng → ''."""
    s = '_'.join(str(raw).split())
    s = ''.join(c for c in s if c.isalnum() or c in '-_.').lstrip('.-')
    return s[:80]


def qos_matching(node, topic):
    """QoS khớp mọi bên phát hiện có: có bên BEST_EFFORT → BEST_EFFORT; mọi bên TRANSIENT_LOCAL → TRANSIENT_LOCAL."""
    pubs = node.get_publishers_info_by_topic(topic)
    best_effort = any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs)
    latched = bool(pubs) and all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in pubs)
    qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
    return qos, best_effort, latched


def strip_option(args, names):
    """Bỏ tuỳ chọn <name> X / <name>=X (mọi tên trong names) khỏi danh sách; trả (danh sách còn lại, giá trị hoặc None)."""
    out, val, skip = [], None, False
    for i, x in enumerate(args):
        if skip:
            skip = False
            continue
        if x in names and i + 1 < len(args):
            val, skip = args[i + 1], True
        elif any(x.startswith(n + '=') for n in names):
            val = x.split('=', 1)[1]
        else:
            out.append(x)
    return out, val


def read_pgm(path):
    """Đọc ảnh PGM nhị phân (P5) → mảng uint8 (hàng 0 = phía TRÊN ảnh)."""
    import numpy as np
    with open(path, 'rb') as f:
        b = f.read()
    parts, i = [], 0
    while len(parts) < 4:
        while b[i:i + 1].isspace():
            i += 1
        if b[i:i + 1] == b'#':
            while b[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not b[j:j + 1].isspace():
            j += 1
        parts.append(b[i:j])
        i = j
    if parts[0] != b'P5':
        raise RuntimeError('%s is not a binary PGM (P5)' % path)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(b[i + 1:i + 1 + w * h], np.uint8).reshape(h, w)


class StringTopic:
    """Nghe 1 topic chuỗi (std_msgs/String …): tự đọc kiểu + trường chuỗi, QoS khớp bên phát (đổi QoS thì đăng ký
    lại), gọi callback(chuỗi gốc) cho mỗi bản tin (bỏ bản tin lặp do đăng ký lại kiểu giữ lại)."""

    def __init__(self, node, topic, callback, say, label):
        self.node, self.topic, self.cb, self.say, self.label = node, topic, callback, say, label
        self.sub, self.qos, self.field, self.cls, self.type_name = None, None, None, None, None
        self.check_at = 0.0       # lần kiểm bên phát gần nhất
        self.ignore = None        # (chuỗi, hạn) – bỏ bản tin lặp ngay sau khi đăng ký lại
        self.last = None          # chuỗi gốc gần nhất đã nhận

    def poll(self):
        """Mỗi 2 s: topic có bên phát → đăng ký nghe với QoS khớp bên phát."""
        if not self.topic or time.time() - self.check_at < 2.0:
            return
        self.check_at = time.time()
        if self.node.count_publishers(self.topic) == 0:
            return
        qos, best_effort, latched = qos_matching(self.node, self.topic)
        if self.sub is not None and self.qos == (best_effort, latched):
            return
        if self.field is None:
            type_name = next((t[0] for n, t in self.node.get_topic_names_and_types() if n == self.topic and t), None)
            if not type_name:
                return
            try:
                from rosidl_runtime_py.utilities import get_message
                cls = get_message(type_name)
            except (AttributeError, ModuleNotFoundError, ValueError) as e:
                self.say('NOTE: cannot load type %s of %s (%s) -> %s not used' % (type_name, self.topic, e,
                                                                                  self.label))
                self.topic = ''
                return
            strs = [f for f, t in cls.get_fields_and_field_types().items() if t.startswith('string')]
            self.field = 'data' if 'data' in strs else (strs[0] if strs else None)
            if self.field is None:
                self.say('NOTE: type %s of %s has no string field -> %s not used' % (type_name, self.topic,
                                                                                    self.label))
                self.topic = ''
                return
            self.cls, self.type_name = cls, type_name
        if self.sub is not None:
            self.node.destroy_subscription(self.sub)
            if self.last is not None:   # kiểu giữ lại có thể gửi lại bản tin cũ ngay khi đăng ký lại → bỏ qua 2 s
                self.ignore = (self.last, time.time() + 2.0)
        self.sub = self.node.create_subscription(self.cls, self.topic, self._on, qos)
        self.qos = (best_effort, latched)
        self.say('LISTENING to %s %s (type %s, %s, %s)' % (self.label, self.topic, self.type_name,
                                                       'BEST_EFFORT' if best_effort else 'RELIABLE',
                                                       'TRANSIENT_LOCAL' if latched else 'VOLATILE'))

    def _on(self, msg):
        """Bản tin tới → callback(chuỗi gốc)."""
        raw = str(getattr(msg, self.field, ''))
        if self.ignore and raw == self.ignore[0] and time.time() < self.ignore[1]:
            return
        self.last = raw
        self.cb(raw)


class MapPublisher:
    """Phát /map (nav_msgs/OccupancyGrid, khung map) từ map.yaml + map.pgm của 1 bản đồ đã lưu.
    Bật sau khi STOP lưu xong bản đồ (HMI có bản đồ để bấm "vị trí hiện tại") và suốt lúc AUTO; tắt khi SLAM mới bắt
    đầu (lúc đó RTAB-Map tự phát /map). RELIABLE + TRANSIENT_LOCAL, phát 1 lần rồi phát LẠI mỗi khi số bên nghe tăng
    (rosbridge nghe /map trước khi có bên phát sẽ chọn kiểu VOLATILE, không nhận được bản giữ lại) và mỗi giây
    nếu every > 0. Ô: theo quy tắc map_server (trinary) p = (255 − v)/255; p > occupied_thresh → 100,
    p < free_thresh → 0, còn lại −1."""

    def __init__(self, node, topic, every, say):
        self.node, self.topic, self.every, self.say = node, topic, every, say
        self.pub, self.msg, self.src = None, None, None
        self.n_sub, self.sent_at, self.resend = 0, 0.0, []

    def load(self, yaml_path):
        """map.yaml → OccupancyGrid."""
        import numpy as np
        import yaml
        from array import array
        from nav_msgs.msg import OccupancyGrid
        cfg = yaml.safe_load(open(yaml_path, encoding='utf-8'))
        img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), cfg['image'])
        a = read_pgm(img).astype(np.float32)
        p = a / 255.0 if int(cfg.get('negate', 0)) else (255.0 - a) / 255.0
        d = np.full(a.shape, -1, np.int8)
        d[p > float(cfg.get('occupied_thresh', 0.65))] = 100
        d[p < float(cfg.get('free_thresh', 0.196))] = 0
        d = d[::-1]                        # OccupancyGrid bắt đầu từ hàng DƯỚI cùng
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.resolution = float(cfg['resolution'])
        m.info.height, m.info.width = d.shape
        m.info.origin.position.x, m.info.origin.position.y = float(cfg['origin'][0]), float(cfg['origin'][1])
        m.info.origin.orientation.w = 1.0
        m.data = array('b', np.ascontiguousarray(d).tobytes())
        return m

    def show(self, map_dir, why):
        """Phát bản đồ trong map_dir (đọc lại nếu file đổi); không có map.yaml → ngừng phát + báo."""
        if not self.topic:
            return
        y = os.path.join(map_dir or '', 'map.yaml')
        if not map_dir or not os.path.isfile(y):
            self.hide()
            self.say('NOTE: %s has no map.yaml -> %s not published' % (map_dir, self.topic))
            return
        key = (y, os.path.getmtime(y), os.path.getmtime(os.path.join(map_dir, 'map.pgm')))
        if key != self.src:
            try:
                self.msg = self.load(y)
            except Exception as e:      # noqa: BLE001 – file hỏng: báo, không làm sập chương trình nghe lệnh
                self.hide()
                self.say('ERROR reading map %s (%s) -> %s not published' % (y, e, self.topic))
                return
            self.src = key
        if self.pub is None:
            qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            from nav_msgs.msg import OccupancyGrid
            self.pub = self.node.create_publisher(OccupancyGrid, self.topic, qos)
        self.n_sub = 0           # bên nghe đã có sẵn cũng được tính là "mới" → phát lại sau 0,5 s / 2 s
        self.publish()
        info = self.msg.info
        self.say('PUBLISHING %s (%s): %s – %d×%d cells %.2f m, origin (%.2f; %.2f); republished for new subscribers%s'
                 % (self.topic, why, map_dir, info.width, info.height, info.resolution, info.origin.position.x,
                    info.origin.position.y, ' + every %g s' % self.every if self.every > 0 else ''))

    def publish(self):
        """Gửi bản tin (giờ = lúc gửi)."""
        self.msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(self.msg)
        self.sent_at = time.time()

    def hide(self, why=None):
        """Ngừng phát (huỷ bên phát /map của chương trình này)."""
        if self.pub is not None:
            self.node.destroy_publisher(self.pub)
            self.pub = None
            if why:
                self.say('STOPPED publishing %s (%s)' % (self.topic, why))

    def tick(self):
        """Mỗi vòng: số bên nghe tăng → phát lại sau 0,5 s và 2 s (bên nghe VOLATILE vừa kết nối có thể chưa sẵn
        sàng nhận – đã thấy lỡ gói khi phát ngay); quá `every` giây → phát lại."""
        if self.pub is None:
            return
        now = time.time()
        n = self.pub.get_subscription_count()
        if n > self.n_sub:
            self.resend = [now + 0.5, now + 2.0]
        self.n_sub = n
        if self.resend and now >= self.resend[0]:
            self.resend.pop(0)
            self.publish()
        elif self.every > 0 and now - self.sent_at >= self.every:
            self.publish()


class CommandListener:
    """Nghe /cmd_in; quản lý 1 tiến trình: run_mapping.py (SLAM) hoặc run_localization.py (AUTO); Ctrl+C khi STOP."""

    def __init__(self, topic, msg_type, common_args, map_root, loc_map, name_topic='/map_name',
                 map_topic='/map', map_every=0.0, selected_topic='/selected_map'):
        self.topic, self.forced_type = topic, msg_type
        self.pending_name = None       # tên /map_name đã nhận, chờ lệnh SLAM kế tiếp
        self.want_name = None          # tên dùng cho lệnh SLAM đang chờ thực hiện
        self.want_at = 0.0             # lúc nhận lệnh SLAM/AUTO đang chờ (để chờ tên / bản đồ chọn tới chậm)
        self.selected = None           # bản đồ HMI chọn để định vị (tên đã lọc) – nhớ tới khi chọn khác / SLAM mới
        self.selected_at = 0.0         # lúc nhận lựa chọn đó
        self.selected_path = None      # đường dẫn đầy đủ nếu HMI gửi đường dẫn
        self.loc_map_now = None        # bản đồ (thư mục) của lượt định vị đang chạy
        self.want_switch = False       # đang định vị mà HMI chọn bản đồ khác → khởi động lại định vị
        self.last_pose_at = 0.0        # lúc nhận original_poss hợp lệ gần nhất
        self.prev_msg_pose = None      # original_poss của bản tin AUTO trước (để biết người dùng bấm chỗ MỚI)
        self.common_args, self.map_root, self.loc_map = common_args, map_root, loc_map
        self.node = rclpy.create_node('command_listener')
        self.name_in = StringTopic(self.node, name_topic, self.on_name, self.say, 'new map name (SLAM)')
        self.sel_in = StringTopic(self.node, selected_topic, self.on_selected, self.say, 'map selected for localization')
        self.init_pub = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.sub = None
        self.last_mode = None        # mode SLAM/STOP/AUTO gần nhất đã nhận (để chỉ phản ứng khi đổi)
        self.want = None             # việc đang chờ thực hiện: 'map' | 'loc' | None
        self.want_stop = False       # có lệnh STOP chưa thực hiện
        self.want_pose = None        # toạ độ cho lượt định vị sắp bật
        self.loc_failed = False      # AUTO vừa rồi với bản đồ chọn không tồn tại → chờ HMI chọn lại
        self.proc = None             # tiến trình đang chạy
        self.kind = None             # 'map' | 'loc'
        self.stop_sent_at = None     # lúc đã gửi Ctrl+C cho tiến trình đang chạy
        self.last_map_dir = None     # thư mục bản đồ của lượt SLAM gần nhất
        self.last_pose = None        # original_poss hợp lệ gần nhất (x, y, góc độ, chuỗi mô tả)
        self.applied_pose = None     # toạ độ đã dùng cho lượt định vị đang chạy
        self.pending_init = None     # toạ độ mới chờ gửi /initialpose (khi RTAB-Map đã nghe)
        self.quit = False
        self.last_other = None       # mode lạ gần nhất đã báo (khỏi báo lặp)
        self.maps = MapPublisher(self.node, map_topic, map_every, self.say)   # /map khi STOP (sau vẽ) + AUTO

    def say(self, text):
        """In ra terminal (kèm giờ)."""
        print('[cmd_in %s] %s' % (datetime.datetime.now().strftime('%H:%M:%S'), text), flush=True)

    # ---------------------------------------------------------- đăng ký nghe topic
    def topic_type(self):
        """Tên kiểu bản tin của topic trên đồ thị ROS (vd 'abc_msgs/msg/Command'); chưa có bên phát → None."""
        if self.forced_type:
            return self.forced_type
        for name, types in self.node.get_topic_names_and_types():
            if name == self.topic and types:
                return types[0]
        return None

    def qos_for_publishers(self):
        """Mọi bên phát RELIABLE → nghe RELIABLE (không mất lệnh); có bên BEST_EFFORT → nghe BEST_EFFORT (mới khớp)."""
        pubs = self.node.get_publishers_info_by_topic(self.topic)
        best_effort = any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs)
        return QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                          reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE), best_effort

    def try_subscribe(self):
        """Khi /cmd_in đã có bên phát: nạp kiểu bản tin rồi đăng ký nghe. Trả True nếu đã nghe được."""
        if self.sub is not None:
            return True
        type_name = self.topic_type()
        if not type_name or (not self.forced_type and self.node.count_publishers(self.topic) == 0):
            return False
        try:
            from rosidl_runtime_py.utilities import get_message
            msg_cls = get_message(type_name)
        except (AttributeError, ModuleNotFoundError, ValueError) as e:
            launcher.fail('cannot load message type %s of %s (%s).\n   Source the workspace that has this message '
                          'package, e.g.:\n'
                          '   python3 run_on_command.py --source /home/vistar/projects/ROBOT_HMI/ros2_ws/install/setup.bash'
                          % (type_name, self.topic, e))
        if 'mode' not in msg_cls.get_fields_and_field_types():
            launcher.fail('type %s has no "mode" field' % type_name)
        qos, best_effort = self.qos_for_publishers()
        self.sub = self.node.create_subscription(msg_cls, self.topic, self.on_command, qos)
        self.say('LISTENING to %s (type %s, %s). Waiting for mode: SLAM = mapping, STOP = stop (+ save), '
                 'AUTO = localization at original_poss.' % (self.topic, type_name,
                                                           'BEST_EFFORT' if best_effort else 'RELIABLE'))
        return True

    # ---------------------------------------------------------- /map_name (tên SLAM) + /selected_map (chọn để định vị)
    def on_name(self, raw):
        """Bản tin /map_name: nhớ tên cho lệnh SLAM kế tiếp (hoặc lệnh SLAM vừa tới ≤ 0,5 s trước)."""
        name = clean_name(raw)
        if not name:
            self.say('received map name "%s" -> empty after cleaning, ignored' % raw)
            return
        note = '' if name == raw else ' (cleaned from "%s")' % raw
        if self.want == 'map' and self.want_name is None and time.time() - self.want_at < NAME_WAIT:
            self.want_name = name
            self.say('received map name "%s"%s right after the command -> used for this mapping run' % (name, note))
        else:
            self.pending_name = name
            self.say('received map name "%s"%s -> used for the next SLAM command' % (name, note))

    def resolve_map(self, sel, path=None):
        """Bản đồ chọn → (giá trị --map, thư mục bản đồ); không có rtabmap.db → (None, thư mục đã tìm)."""
        if sel in BUNDLED_ALIASES:
            return 'vkist_floor2', launcher.BUNDLED_MAPS['vkist_floor2']
        d = path or self.map_dir_of(sel)
        return (d if os.path.isfile(os.path.join(d, 'rtabmap.db')) else None), d

    def on_selected(self, raw):
        """Bản tin /selected_map: nhớ bản đồ để định vị; không chạy gì → phát nó lên /map; đang định vị bản đồ
        khác → định vị lại trên bản đồ mới."""
        text = raw.strip()
        path = None
        if '/' in text:     # HMI gửi đường dẫn đầy đủ tới thư mục bản đồ, hoặc tới 1 file trong đó (vd .../map.yaml)
            path = os.path.abspath(os.path.expanduser(text.rstrip('/')))
            if os.path.isfile(path) or os.path.splitext(path)[1].lower() in MAP_FILE_EXTS:
                path = os.path.dirname(path)
            name = clean_name(os.path.basename(path))
        else:
            name = clean_name(text)
        if not name:
            self.say('received selected map "%s" -> empty after cleaning, ignored' % raw)
            return
        if name == self.selected and path == self.selected_path:
            return          # HMI phát lặp lại cùng lựa chọn
        self.selected, self.selected_path, self.selected_at = name, path, time.time()
        map_arg, map_dir = self.resolve_map(name, path)
        if map_arg is None:
            self.say('ERROR: selected map "%s" does not exist (%s has no rtabmap.db) -> AUTO will NOT localize until '
                     'another map is selected. Available: %s' % (raw, map_dir, ', '.join(self.known_maps()[:15])))
            return
        self.say('received map selected for localization "%s" -> %s' % (raw, map_dir))
        if self.loc_failed and self.last_mode in LOC_WORDS and self.want is None:
            self.loc_failed = False
            self.want, self.want_pose, self.want_at = 'loc', None, time.time()
            self.say('the previous AUTO had no valid map -> localizing now on "%s" (start pose of the map)'
                     % name)
            return
        if self.kind == 'loc' and self.proc is not None and self.stop_sent_at is None:
            if os.path.abspath(map_dir) != os.path.abspath(self.loc_map_now or ''):
                self.want, self.want_pose, self.want_switch = 'loc', None, True
                self.say('localizing on another map -> RESTARTING localization on "%s" at its start pose '
                         '(if the robot is elsewhere, click "current position" again)' % name)
            return
        if self.proc is None and self.want is None:
            self.maps.show(map_dir, 'selected map')   # HMI có bản đồ để bấm "vị trí hiện tại"

    @staticmethod
    def map_dir_of(name):
        """Thư mục bản đồ của tên: ~/RBV1_output/maps/<tên>."""
        return os.path.join(MAPS_ROOT, name)

    @staticmethod
    def known_maps():
        """Các tên bản đồ có sẵn (thư mục có rtabmap.db), mới nhất trước, cộng bản đồ trong gói."""
        ds = [d for d in glob.glob(os.path.join(MAPS_ROOT, '*')) if os.path.isfile(os.path.join(d, 'rtabmap.db'))]
        ds.sort(key=os.path.getmtime, reverse=True)
        return [os.path.basename(d) for d in ds] + list(BUNDLED_ALIASES[:1])

    # ---------------------------------------------------------- đọc toạ độ original_poss
    @staticmethod
    def read_pose(msg):
        """original_poss → (x, y, góc độ, mô tả); trống (giờ 0 và toạ độ 0) → None."""
        ps = getattr(msg, 'original_poss', None)
        if ps is None or not hasattr(ps, 'pose'):
            return None
        p, q, st = ps.pose.position, ps.pose.orientation, ps.header.stamp
        if st.sec == 0 and st.nanosec == 0 and abs(p.x) < 1e-6 and abs(p.y) < 1e-6:
            return None
        n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        yaw = 0.0 if n < 1e-6 else math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                                           1 - 2 * (q.y * q.y + q.z * q.z)))
        frame = ps.header.frame_id or '(empty)'
        text = 'x=%.3f y=%.3f yaw=%.1f° (frame %s%s)' % (p.x, p.y, yaw, frame,
                                                       ', quaternion = 0 -> yaw 0' if n < 1e-6 else '')
        if ps.header.frame_id not in ('', 'map'):
            text += ' – NOTE: not the map frame'
        return (p.x, p.y, yaw, text)

    @staticmethod
    def pose_moved(a, b):
        """2 toạ độ khác nhau đáng kể (người dùng bấm chỗ mới)?"""
        if a is None or b is None:
            return a is not b
        dyaw = abs((a[2] - b[2] + 180.0) % 360.0 - 180.0)
        return math.hypot(a[0] - b[0], a[1] - b[1]) > NEW_POSE_DIST or dyaw > NEW_POSE_YAW

    # ---------------------------------------------------------- nhận lệnh
    def on_command(self, msg):
        """Bản tin /cmd_in: xử lý khi mode đổi sang SLAM / STOP / AUTO; AUTO lặp chỉ xem toạ độ có đổi không."""
        mode = str(getattr(msg, 'mode', '')).strip().upper()
        pose = self.read_pose(msg)
        # người dùng bấm chỗ MỚI = original_poss khác bản tin trước (HMI gửi lặp lại cùng toạ độ ở mọi bản tin)
        clicked = pose is not None and self.pose_moved(pose, self.prev_msg_pose)
        if pose is not None:
            self.prev_msg_pose = pose
            if clicked or self.last_pose is None:
                self.last_pose, self.last_pose_at = pose, time.time()
        if mode not in START_WORDS | STOP_WORDS | LOC_WORDS:
            if mode != self.last_other:
                self.say('received mode "%s" -> not SLAM/STOP/AUTO, ignored' % mode)
                self.last_other = mode
            return
        self.last_other = None
        if mode == self.last_mode:
            if mode in LOC_WORDS and clicked:
                if self.kind == 'loc' and self.proc is not None and self.stop_sent_at is None and not self.want_switch:
                    if self.pose_moved(pose, self.applied_pose):
                        self.say('AUTO with a NEW pose %s -> sending /initialpose' % pose[3])
                        self.pending_init = pose
                elif self.want == 'loc':
                    self.want_pose = pose   # chưa bật định vị: dùng toạ độ người dùng vừa bấm
            return
        self.last_mode = mode
        self.loc_failed = False
        self.want_at = time.time()
        if mode in START_WORDS:
            self.want_name, self.pending_name = self.pending_name, None   # tên /map_name đã nhận trước lệnh (1 lần)
        if mode in START_WORDS:
            self.say('received mode SLAM' + (' – map name "%s"' % self.want_name if self.want_name else ''))
            self.want, self.want_stop = 'map', False
        elif mode in STOP_WORDS:
            self.say('received mode STOP')
            self.want, self.want_stop = None, True
        else:
            # bản đồ được chọn SAU lần bấm toạ độ gần nhất → toạ độ đó thuộc bản đồ khác: dùng chỗ xuất phát của
            # bản đồ đã chọn (HMI gửi lặp lại original_poss cũ ở mọi bản tin)
            sel_newer = self.selected is not None and self.selected_at > self.last_pose_at
            use = None if sel_newer else (pose if pose is not None else self.last_pose)
            if sel_newer:
                src = 'map just selected, "current position" not clicked on it yet -> using the start pose of the map'
            elif pose is not None:
                src = 'pose from the AUTO message'
            elif use is not None:
                src = 'AUTO message has no pose -> using the last pose received'
            else:
                src = 'NOTE: no pose received yet -> using the start pose of the map (start_pose.txt)'
            self.say('received mode AUTO%s – %s%s' % (' – selected map "%s"' % self.selected if self.selected else '',
                                                     src, (': ' + use[3]) if use else ''))
            self.want, self.want_stop, self.want_pose = 'loc', False, use

    # ---------------------------------------------------------- bật / dừng
    def running(self):
        """Đang có tiến trình chạy không (dọn biến khi nó đã thoát)."""
        if self.proc is not None and self.proc.poll() is not None:
            code = self.proc.returncode
            self.say('%s run finished (code %s)%s' % (KIND_NAME[self.kind], code, '' if self.stop_sent_at else
                                                      ' – STOPPED BY ITSELF, not by a command: see the log above'))
            if self.kind == 'map':     # vừa lưu bản đồ → phát nó lên /map cho HMI chọn "vị trí hiện tại"
                self.maps.show(self.last_map_dir, 'map just saved')
            self.proc, self.kind, self.stop_sent_at = None, None, None
            self.applied_pose, self.pending_init, self.loc_map_now = None, None, None
        return self.proc is not None

    def launch(self, kind, cmd, env=None):
        """Chạy cmd trong nhóm tiến trình riêng (để gửi Ctrl+C cho cả nhóm khi STOP)."""
        self.say('START %s: %s' % (KIND_NAME[kind], ' '.join(shlex.quote(x) for x in cmd[1:])))
        self.proc = subprocess.Popen(cmd, cwd=PKG_DIR, start_new_session=True, env=env,
                                     preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        self.kind, self.stop_sent_at = kind, None

    def start_mapping(self, name=None):
        """python3 run_mapping.py --output <thư mục> <tuỳ chọn>; thư mục = maps/<tên> (có tên) hoặc theo ngày giờ."""
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        if name:
            self.last_map_dir = self.map_dir_of(name)
            if os.path.isdir(self.last_map_dir) and os.listdir(self.last_map_dir):
                old = self.last_map_dir + '_old_' + stamp
                os.rename(self.last_map_dir, old)
                self.say('a map named "%s" already exists -> old one renamed to %s (not deleted)'
                         % (name, os.path.basename(old)))
        else:
            self.last_map_dir = self.map_root or os.path.join(MAPS_ROOT, stamp)
        if self.selected:
            self.say('clearing selected map "%s" (/selected_map): AUTO after this mapping run uses the new map, '
                     'unless the HMI selects again' % self.selected)
            self.selected, self.selected_path = None, None
        self.maps.hide('new mapping run started – RTAB-Map publishes /map itself')   # tránh 2 bên phát (map_saver lưu nhầm)
        self.launch('map', [sys.executable, os.path.join(PKG_DIR, 'run_mapping.py'), '--output', self.last_map_dir]
                    + self.common_args)

    def start_localization(self, pose):
        """python3 run_localization.py <tuỳ chọn> --map <bản đồ> [-- X Y YAW]; bản đồ = bản đồ HMI chọn (/selected_map),
        không chọn thì --map của lệnh / bản đồ vừa vẽ / mới nhất. Trả False (không bật) khi bản đồ chọn không có."""
        if self.selected:
            map_arg, map_dir = self.resolve_map(self.selected, self.selected_path)
            src = 'map selected via %s' % self.sel_in.topic
            if map_arg is None:
                self.say('ERROR: selected map "%s" does not exist (%s has no rtabmap.db) -> localization NOT started, '
                         'waiting for the HMI to select again. Available: %s'
                         % (self.selected, map_dir, ', '.join(self.known_maps()[:15])))
                return False
        elif self.loc_map:
            map_arg, src = self.loc_map, '--map option'
        elif self.last_map_dir and os.path.isfile(os.path.join(self.last_map_dir, 'rtabmap.db')):
            map_arg, src = self.last_map_dir, 'map just built'
        else:
            map_arg, src = None, 'no map built / selected -> newest map in %s' % MAPS_ROOT
        cmd = [sys.executable, os.path.join(PKG_DIR, 'run_localization.py')] + self.common_args
        if map_arg:
            cmd += ['--map', map_arg]
        if pose is not None:
            cmd += ['--', '%.3f' % pose[0], '%.3f' % pose[1], '%.1f' % pose[2]]
        self.say('map for localization: %s [%s]' % (map_arg or '(default)', src))
        env = None
        # cùng bản đồ run_localization.py sẽ chọn (vkist_floor2 → bản đồ trong gói; không ghi → mới nhất / trong gói)
        bundled = launcher.BUNDLED_MAPS['vkist_floor2']
        if map_arg in BUNDLED_ALIASES:
            map_dir = bundled
        elif map_arg:
            map_dir = map_arg
        else:
            map_dir = launcher.latest_map() or bundled
        self.loc_map_now = map_dir
        if self.maps.topic:
            self.maps.show(map_dir, 'localization')
            if self.maps.pub is not None:
                env = dict(os.environ, VKIST_HIDE_RTABMAP_MAP='1')   # /map của RTAB-Map đổi sang tên ẩn (launch)
        self.launch('loc', cmd, env)
        self.applied_pose, self.pending_init = pose, None
        return True

    def stop_proc(self, why):
        """Gửi Ctrl+C (SIGINT) MỘT lần cho cả nhóm tiến trình đang chạy → vẽ bản đồ thì tự lưu rồi tắt."""
        if self.stop_sent_at is not None:
            return
        self.say('STOP %s (%s) -> %s' % (KIND_NAME[self.kind], why, 'saving the map and shutting down, usually 10–20 s...'
                                         if self.kind == 'map' else 'shutting down, usually a few seconds...'))
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        self.stop_sent_at = time.time()

    def send_initialpose(self, pose):
        """Gửi /initialpose (khung map) như công cụ 2D Pose Estimate; trả False nếu RTAB-Map chưa nghe."""
        if self.node.count_subscribers('/initialpose') == 0:
            return False
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
        m.pose.pose.orientation.z = math.sin(math.radians(pose[2]) / 2)
        m.pose.pose.orientation.w = math.cos(math.radians(pose[2]) / 2)
        self.init_pub.publish(m)
        self.say('sent /initialpose: ' + pose[3])
        return True

    def step(self):
        """Mỗi 0,2 s: thực hiện lệnh đang chờ, theo dõi tiến trình đang chạy."""
        busy = self.running()
        if self.want_stop:
            self.want_stop = False
            if busy:
                self.stop_proc('mode STOP')
            else:
                self.say('STOP but nothing is running -> ignored')
        early = time.time() - self.want_at < NAME_WAIT
        if self.want == 'map' and self.want_name is None and self.name_in.sub is not None and early:
            pass   # chờ thêm chút phòng khi /map_name tới ngay sau lệnh SLAM
        elif self.want == 'loc' and self.selected is None and self.sel_in.sub is not None and early:
            pass   # chờ thêm chút phòng khi /selected_map tới ngay sau lệnh AUTO
        elif self.want is not None:
            if not busy:
                w, self.want = self.want, None
                name, self.want_name = self.want_name, None
                self.want_switch = False
                if w == 'map':
                    self.start_mapping(name)
                elif not self.start_localization(self.want_pose):
                    self.loc_failed = True   # bản đồ chọn không có: chờ HMI chọn lại (AUTO lặp không bật bản đồ khác)
            elif self.stop_sent_at is None:
                if self.want == self.kind and not self.want_switch:
                    self.say('%s already running -> ignored' % KIND_NAME[self.kind])
                    self.want = None
                else:
                    self.stop_proc('switching localization map' if self.want_switch else 'switching to ' + KIND_NAME[self.want])
            # đang lưu / đang tắt: giữ lệnh, làm khi tiến trình cũ thoát xong
        if self.pending_init is not None and busy and self.kind == 'loc' and self.stop_sent_at is None:
            if self.send_initialpose(self.pending_init):
                self.applied_pose, self.pending_init = self.pending_init, None
        if self.stop_sent_at is not None and busy and time.time() - self.stop_sent_at > 300:
            self.say('NOTE: 300 s after the stop command %s has not finished shutting down, still waiting...'
                     % KIND_NAME[self.kind])
            self.stop_sent_at = time.time()

    def spin(self):
        """Vòng chính: chờ /cmd_in có bên phát, nghe lệnh, cho tới khi Ctrl+C / SIGTERM."""
        t_wait = 0.0
        self.say('Waiting for a publisher on %s (ROS_DOMAIN_ID=%s)...' % (self.topic, os.environ.get('ROS_DOMAIN_ID', '0')))
        while not self.quit:
            if not self.try_subscribe() and time.time() - t_wait > 15:
                if t_wait:
                    self.say('still no publisher on %s (HMI not running / different ROS_DOMAIN_ID?)' % self.topic)
                t_wait = time.time()
            self.name_in.poll()
            self.sel_in.poll()
            rclpy.spin_once(self.node, timeout_sec=0.2)
            self.step()
            self.maps.tick()
        if self.running():
            self.stop_proc('Ctrl+C on the command listener')
            while self.running():
                time.sleep(0.5)
        self.say('command listener exiting')


def main():
    """Đọc tuỳ chọn, kiểm FAST-LIO2 1 lần (có thể tự cài), rồi nghe /cmd_in."""
    ap = argparse.ArgumentParser(
        prog='python3 run_on_command.py',
        description='Listen to the command topic: mode SLAM -> mapping, STOP -> stop (+ save the map), AUTO -> '
                    'localization at original_poss. All other options (e.g. --no-display, --rotate, --loop) are '
                    'passed unchanged to run_mapping.py and run_localization.py.')
    ap.add_argument('--topic', default='/cmd_in', help='command topic (default /cmd_in)')
    ap.add_argument('--type', dest='msg_type',
                    help='message type, e.g. abc_msgs/msg/Command (default: read from the ROS graph)')
    ap.add_argument('--source', action='append', default=[],
                    help='setup.bash of the workspace with the /cmd_in message package (may be repeated)')
    ap.add_argument('--config', '--cfg', dest='config', default=launcher.DEFAULT_CONFIG,
                    help='configuration file (passed to run_mapping.py / run_localization.py)')
    ap.add_argument('--map-name-topic', default='/map_name',
                    help='topic with the NEW map name (std_msgs/String) sent by the HMI before SLAM; "" = unused')
    ap.add_argument('--selected-map-topic', default='/selected_map',
                    help='topic with the map selected for LOCALIZATION (std_msgs/String: folder name in %s, full '
                         'path, or vkist_floor2); "" = unused' % MAPS_ROOT)
    ap.add_argument('--map-topic', default='/map',
                    help='after STOP (map just saved) and during AUTO this program publishes the saved map on this '
                         'topic (OccupancyGrid, RELIABLE + TRANSIENT_LOCAL); "" = do not publish')
    ap.add_argument('--map-every', type=float, default=0.0,
                    help='republish /map every N seconds (default 0 = only when a new subscriber appears)')
    ap.add_argument('--map', dest='loc_map',
                    help='map used for AUTO (folder with rtabmap.db, or vkist_floor2); default = map built in the '
                         'previous SLAM run, otherwise the newest map in %s' % MAPS_ROOT)
    a, common_args = ap.parse_known_args()
    if '--bag' in common_args or any(x.startswith('--bag=') for x in common_args):
        launcher.fail('command mode works with live sensors only (no --bag)')
    common_args, map_root = strip_option(common_args, ('--output',))   # --output chỉ cho vẽ bản đồ
    if map_root:
        map_root = os.path.abspath(os.path.expanduser(map_root))
    cfg_path = os.path.abspath(os.path.expanduser(a.config))
    if not os.path.exists(cfg_path):
        launcher.fail('configuration file not found: ' + cfg_path)
    if cfg_path != os.path.abspath(launcher.DEFAULT_CONFIG):
        common_args = ['--config', cfg_path] + common_args
    loc_map = None
    if a.loc_map:
        loc_map = 'vkist_floor2' if a.loc_map in BUNDLED_ALIASES else os.path.abspath(os.path.expanduser(a.loc_map))
    launcher.ensure_fastlio(launcher.load_yaml(cfg_path))   # cài (nếu cần) 1 lần ngay đây, không phải lúc nhận lệnh

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    lis = CommandListener(a.topic, a.msg_type, common_args, map_root, loc_map, a.map_name_topic,
                          a.map_topic, a.map_every, a.selected_map_topic)

    def on_signal(signum, frame):
        """Ctrl+C / kill: báo vòng lặp chính dừng."""
        lis.quit = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        lis.spin()
    finally:
        lis.node.destroy_node()
        rclpy.try_shutdown()
    return 0
