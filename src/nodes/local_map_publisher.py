#!/usr/bin/env python3
"""
LOCAL MAP PUBLISHER – bản đồ cục bộ độ phân giải cao quanh robot, phát khi motion planning yêu cầu   [tự viết, rclpy + numpy]

Dùng khi căn robot (lùi) vào kệ/chuồng: motion planning gửi /local_map_release với local_map = 1 → node phát
/local_map (nav_msgs/OccupancyGrid, khung map, ô 1 cm); local_map = 0 → ngừng phát (và ngừng nghe đám điểm cho đỡ tốn
CPU). /map và /odom không bị ảnh hưởng.

Nguồn dữ liệu: đám điểm FAST-LIO2 ĐANG quét (đã sửa méo bằng IMU, 2 LiDAR đã ghép, khung body, ~12 lần/giây) – KHÔNG
cắt từ bản đồ đã SLAM (bản đồ đó chỉ có ô 5 cm, có thể đã cũ). Gom các lần quét trong keep_time giây gần nhất (lần quét
L2 rất thưa, gom lại thì cạnh kệ mới liền), giữ ở khung odom (camera_init, trơn, không nhảy); khi phát thì đổi sang
khung map bằng CÙNG TF map → camera_init mà /odom dùng → vị trí kệ và vị trí robot (/odom) luôn khớp nhau.

Lưới: hình vuông size × size mét, trục theo khung map, tâm đặt cách robot center_offset mét dọc hướng robot (âm = phía
sau – robot lùi vào kệ). Ô có ≥ min_hits điểm (trong dải cao z_min..z_max so với base_link) = 100; ô nằm giữa robot và
vật cản gần nhất theo cùng hướng nhìn = 0 (trống); còn lại = −1 (chưa biết).

/local_map_release: tự đọc kiểu bản tin (bản tin riêng của motion planning, std_msgs/Int8, Bool…) và QoS bên phát; lấy
trường release_field (mặc định local_map; không có thì data, rồi trường số/bool đầu tiên). Kiểu bản tin riêng phải nạp
được trong môi trường (source workspace chứa kiểu đó – run_on_command.py --source … đã làm; chạy tay thì đặt
local_map.source trong cấu hình).
"""
import math
import time
from array import array

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
import tf2_ros

PENDING_MAX_WAIT = 3.0       # s, lần quét chờ TF tối đa (so với lần quét mới nhất) rồi bỏ
NUMERIC_PREFIXES = ('bool', 'boolean', 'int', 'uint', 'byte', 'char', 'octet', 'float', 'double')


def matrix_from_transform(tr):
    """geometry_msgs/Transform → ma trận 4×4."""
    q, t = tr.rotation, tr.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def xyz_from_cloud(msg):
    """PointCloud2 → mảng N×3 float32 (bỏ điểm NaN/vô cực)."""
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in ('x', 'y', 'z')) or msg.width * msg.height == 0:
        return np.zeros((0, 3), np.float32)
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                   'offsets': [off['x'], off['y'], off['z']], 'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
    p = np.stack([a['x'], a['y'], a['z']], axis=1)
    return p[np.isfinite(p).all(axis=1)]


def fill_angle_gaps(nearest, max_gap):
    """Tầm nhìn theo từng hướng (vòng tròn, inf = hướng không có điểm): khe inf dài ≤ max_gap hướng nằm giữa 2 hướng
    có điểm → lấy tầm NGẮN hơn của 2 hướng đó (L2 quét thưa, khe giữa 2 tia kề nhau không phải là chỗ trống thật)."""
    nb = len(nearest)
    fin = np.isfinite(nearest)
    if max_gap <= 0 or fin.all() or not fin.any():
        return nearest
    idx = np.arange(nb)
    d = np.concatenate([np.where(fin, idx, -1), np.where(fin, idx + nb, -1)])
    prev = np.maximum.accumulate(d)[nb:]                      # hướng có điểm gần nhất phía trước (chỉ số không vòng)
    d2 = np.concatenate([np.where(fin, idx, 3 * nb), np.where(fin, idx + nb, 3 * nb)])
    nxt = np.minimum.accumulate(d2[::-1])[::-1][:nb]          # hướng có điểm gần nhất phía sau
    gap = nxt - (prev - nb) - 1                               # số hướng trống của khe chứa hướng đang xét
    fill = ~fin & (gap <= max_gap)
    out = nearest.copy()
    out[fill] = np.minimum(nearest[prev[fill] % nb], nearest[nxt[fill] % nb])
    return out


def close_gaps(occ, k):
    """Đóng hình thái học (nở rồi co, ô vuông cạnh 2k+1) trên lưới vật cản 2D: nối chấm cách nhau ≤ 2k ô, không làm
    dày tường thẳng. Kết quả gộp với lưới gốc (không bỏ ô vật cản nào)."""
    def shift_or(a, k):
        """Nở: ô = True nếu có ô True trong ô vuông cạnh 2k+1 quanh nó."""
        p = np.pad(a, k)
        out = np.zeros_like(a)
        for dy in range(2 * k + 1):
            for dx in range(2 * k + 1):
                out |= p[dy:dy + a.shape[0], dx:dx + a.shape[1]]
        return out

    dil = shift_or(occ, k)
    ero = ~shift_or(~dil, k)                                  # co = phủ định của nở phần bù
    return occ | ero


class LocalMapPublisher(Node):
    """Nghe /local_map_release; khi bật thì gom đám điểm FAST-LIO2 và phát /local_map ô 1 cm quanh robot."""

    def __init__(self):
        super().__init__('local_map_publisher')
        P = self.declare_parameter
        self.release_topic = P('release_topic', '/local_map_release').value
        self.release_field = P('release_field', 'local_map').value
        self.out_topic = P('out_topic', '/local_map').value
        self.cloud_topic = P('cloud_topic', '/_vkist/fastlio/cloud_registered_body').value
        self.map_frame = P('map_frame', 'map').value
        self.odom_frame = P('odom_frame', 'camera_init').value
        self.base_frame = P('base_frame', 'base_link').value
        self.res = float(P('resolution', 0.01).value)          # m/ô
        self.size = float(P('size', 5.0).value)                # m, cạnh hình vuông
        self.center_offset = float(P('center_offset', 0.0).value)    # m dọc hướng robot (âm = phía sau)
        self.z_min = float(P('z_min', -0.05).value)            # m so với base_link (base_link cao 0,10 m trên sàn)
        self.z_max = float(P('z_max', 1.5).value)
        self.keep_time = float(P('keep_time', 1.0).value)      # s, gom các lần quét gần nhất
        self.rate = float(P('rate', 12.0).value)               # lần phát / giây (đám điểm FAST-LIO2 ~12 lần/giây)
        self.min_hits = int(P('min_hits', 1).value)
        self.free_space = bool(P('free_space', True).value)    # tính ô trống theo hướng nhìn
        self.ray_bins = int(P('ray_bins', 1440).value)         # số hướng chia quanh robot (0,25°)
        # hướng không có điểm nào (khe giữa các vạch quét của L2, đo 18/12: trung vị 2,8°, 90 % ≤ 6°) lấy theo hướng kề 2 bên nếu khe ≤ fill_gaps_deg độ
        self.fill_gaps_deg = float(P('fill_gaps_deg', 6.0).value)
        # nối chấm vật cản cách nhau ≤ close_cells ô (đóng hình thái học; không làm dày tường); 0 = tắt
        self.close_cells = int(P('close_cells', 1).value)
        self.n = int(round(self.size / self.res))
        self.build_s = 0.0           # tổng thời gian dựng lưới (để in khi tắt)

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = None      # chỉ nghe /tf khi đang bật (lúc chờ lệnh không tốn CPU giải mã /tf)
        self.pub = self.create_publisher(OccupancyGrid, self.out_topic,
                                         QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                                    reliability=ReliabilityPolicy.RELIABLE,
                                                    durability=DurabilityPolicy.VOLATILE))
        self.active = False
        self.cloud_sub = None
        self.scans = []              # [(giây, mảng N×3 trong khung odom)]
        self.pending = []            # [(stamp, frame, mảng N×3 khung body)] – lần quét chờ TF
        self.n_used = self.n_dropped = 0
        self.last_stamp = None
        self.release_sub, self.release_cls, self.release_qos, self.field = None, None, None, None
        self.release_check_at = 0.0
        self.release_failed = False
        self.warned = {}
        self.publish_count = 0
        self.create_timer(1.0 / self.rate, self.on_timer)
        self.create_timer(1.0, self.poll_release)
        self.get_logger().info('local map: waiting for %s (field %s) -> %s, %.0f cm cells, %.1f×%.1f m, '
                               'center %.1f m %s robot' % (self.release_topic, self.release_field, self.out_topic,
                                                           self.res * 100, self.size, self.size,
                                                           abs(self.center_offset),
                                                           'behind' if self.center_offset < 0 else 'ahead of'))

    # ------------------------------------------------------------------ /local_map_release
    def poll_release(self):
        """Mỗi 2 s: /local_map_release có bên phát → đăng ký nghe với kiểu + QoS khớp bên phát."""
        if self.release_failed or time.time() - self.release_check_at < 2.0:
            return
        self.release_check_at = time.time()
        pubs = self.get_publishers_info_by_topic(self.release_topic)
        if not pubs:
            return
        best_effort = any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs)
        latched = all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in pubs)
        if self.release_sub is not None and self.release_qos == (best_effort, latched):
            return
        if self.release_cls is None:
            type_name = next((t[0] for n, t in self.get_topic_names_and_types()
                              if n == self.release_topic and t), None)
            if not type_name:
                return
            try:
                from rosidl_runtime_py.utilities import get_message
                cls = get_message(type_name)
            except (AttributeError, ModuleNotFoundError, ValueError) as e:
                self.get_logger().error('cannot load message type %s of %s (%s): source the workspace that defines '
                                        'it (run_on_command.py --source …, or local_map.source in the config)'
                                        % (type_name, self.release_topic, e))
                self.release_failed = True
                return
            fields = cls.get_fields_and_field_types()
            numeric = [f for f, t in fields.items() if t.split('[')[0].startswith(NUMERIC_PREFIXES)
                       and '[' not in t and not t.startswith('sequence')]
            for cand in (self.release_field, 'local_map', 'data'):
                if cand in numeric:
                    self.field = cand
                    break
            else:
                self.field = numeric[0] if numeric else None
            if self.field is None:
                self.get_logger().error('message type %s of %s has no number/bool field -> local map disabled'
                                        % (type_name, self.release_topic))
                self.release_failed = True
                return
            self.release_cls = cls
            self.get_logger().info('%s: type %s, using field "%s"' % (self.release_topic, type_name, self.field))
        if self.release_sub is not None:
            self.destroy_subscription(self.release_sub)
        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
        self.release_sub = self.create_subscription(self.release_cls, self.release_topic, self.on_release, qos)
        self.release_qos = (best_effort, latched)
        self.get_logger().info('LISTENING to %s (%s, %s)' % (self.release_topic,
                                                             'BEST_EFFORT' if best_effort else 'RELIABLE',
                                                             'TRANSIENT_LOCAL' if latched else 'VOLATILE'))

    def on_release(self, msg):
        """local_map = 1 → bật; 0 → tắt (chỉ ghi log khi trạng thái đổi)."""
        v = getattr(msg, self.field, 0)
        try:
            on = float(v) != 0.0
        except (TypeError, ValueError):
            on = str(v).strip().lower() in ('1', 'true', 'on')
        if on == self.active:
            return
        self.active = on
        if on:
            self.scans, self.pending, self.publish_count, self.n_used, self.n_dropped = [], [], 0, 0, 0
            self.build_s = 0.0
            self.start_tf()
            self.cloud_sub = self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud,
                                                      qos_profile_sensor_data)
            self.get_logger().info('%s = %s -> PUBLISHING %s' % (self.field, v, self.out_topic))
        else:
            if self.cloud_sub is not None:
                self.destroy_subscription(self.cloud_sub)
                self.cloud_sub = None
            self.stop_tf()
            self.scans, self.pending = [], []
            self.get_logger().info('%s = %s -> STOPPED %s (%d messages sent; scans used %d, dropped %d; '
                                   'build %.1f ms/message)'
                                   % (self.field, v, self.out_topic, self.publish_count, self.n_used, self.n_dropped,
                                      1000.0 * self.build_s / max(self.publish_count, 1)))

    def start_tf(self):
        """Bắt đầu nghe /tf + /tf_static: node riêng, luồng riêng (/tf_static giữ lại nên có ngay)."""
        if self.tf_listener is None:
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, None, spin_thread=True)

    def stop_tf(self):
        """Ngừng nghe /tf: dừng luồng, huỷ đăng ký, huỷ node riêng của bộ nghe."""
        lis, self.tf_listener = self.tf_listener, None
        if lis is None:
            return
        lis.executor.shutdown()
        lis.dedicated_listener_thread.join(timeout=2.0)
        lis.unregister()
        lis.node.destroy_node()

    # ------------------------------------------------------------------ đám điểm
    def warn_once(self, key, text):
        """Ghi cảnh báo tối đa 1 lần / 10 s cho mỗi loại."""
        if time.time() - self.warned.get(key, 0.0) > 10.0:
            self.warned[key] = time.time()
            self.get_logger().warning(text)

    def on_cloud(self, msg):
        """Lần quét mới (khung body): cất vào hàng chờ, rồi đổi sang khung odom những lần quét đã có TF."""
        p = xyz_from_cloud(msg)
        if len(p):
            self.pending.append((msg.header.stamp, msg.header.frame_id, p))
        self.resolve_pending()

    def resolve_pending(self):
        """Lần quét chờ TF đúng thời điểm của nó (TF FAST-LIO2 có lúc tới SAU đám điểm): có TF → đổi sang khung odom,
        cất vào bộ gom; chờ quá PENDING_MAX_WAIT giây (so với lần quét mới nhất) → bỏ."""
        while self.pending:
            st, frame, p = self.pending[0]
            stamp = Time.from_msg(st)
            if self.tf_buffer.can_transform(self.odom_frame, frame, stamp):
                tr = self.tf_buffer.lookup_transform(self.odom_frame, frame, stamp)
            else:
                newest = Time.from_msg(self.pending[-1][0]).nanoseconds * 1e-9
                if newest - stamp.nanoseconds * 1e-9 <= PENDING_MAX_WAIT:
                    return                         # chờ thêm (giữ thứ tự thời gian)
                self.pending.pop(0)
                self.n_dropped += 1
                self.warn_once('tf_scan', 'no TF %s <- %s for a scan after %.0f s -> scan dropped (%d so far)'
                               % (self.odom_frame, frame, PENDING_MAX_WAIT, self.n_dropped))
                continue
            self.pending.pop(0)
            T = matrix_from_transform(tr.transform)
            q = (p @ T[:3, :3].T.astype(np.float32)) + T[:3, 3].astype(np.float32)
            t = stamp.nanoseconds * 1e-9
            self.scans.append((t, q))
            self.scans = [(s_, q_) for s_, q_ in self.scans if s_ >= t - self.keep_time]
            self.last_stamp = st
            self.n_used += 1

    # ------------------------------------------------------------------ dựng + phát lưới
    def on_timer(self):
        """Mỗi 1/rate giây (khi bật): đổi điểm đã gom sang khung map, dựng lưới quanh robot, phát /local_map."""
        if not self.active:
            return
        self.resolve_pending()
        if not self.scans:
            return
        try:
            m_o = self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, Time())
            m_b = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except tf2_ros.TransformException as e:
            self.warn_once('tf_map', 'no TF %s <- %s/%s: %s' % (self.map_frame, self.odom_frame, self.base_frame, e))
            return
        T = matrix_from_transform(m_o.transform)
        B = matrix_from_transform(m_b.transform)
        rx, ry, rz = B[0, 3], B[1, 3], B[2, 3]
        yaw = math.atan2(B[1, 0], B[0, 0])
        cx, cy = rx + self.center_offset * math.cos(yaw), ry + self.center_offset * math.sin(yaw)
        ox, oy = cx - self.size / 2.0, cy - self.size / 2.0      # góc dưới-trái lưới (khung map)
        n, res = self.n, self.res

        pts = np.concatenate([q for _, q in self.scans])
        pts = pts @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)
        h = pts[:, 2] - rz
        t_build = time.perf_counter()
        pts = pts[(h >= self.z_min) & (h <= self.z_max)]
        ix = np.floor((pts[:, 0] - ox) / res).astype(np.int64)
        iy = np.floor((pts[:, 1] - oy) / res).astype(np.int64)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        hits = np.bincount(iy[ok] * n + ix[ok], minlength=n * n)
        occupied = hits >= self.min_hits
        if self.close_cells > 0 and occupied.any():
            occupied = close_gaps(occupied.reshape(n, n), self.close_cells).ravel()

        grid = np.full(n * n, -1, np.int8)
        if self.free_space and len(pts):
            # ô trống: trong mỗi hướng nhìn từ robot, ô gần hơn điểm gần nhất theo hướng đó (trừ 2 ô) là trống.
            # Dùng MỌI điểm trong dải cao (cả điểm ngoài lưới: tia tới tường xa cũng đi qua lưới), không chỉ ô vật cản.
            bins = self.ray_bins
            px_, py_ = pts[:, 0] - rx, pts[:, 1] - ry
            pb = ((np.arctan2(py_, px_) + math.pi) / (2 * math.pi) * bins).astype(np.int64) % bins
            nearest = np.full(bins, np.inf)
            np.minimum.at(nearest, pb, np.hypot(px_, py_))
            nearest = fill_angle_gaps(nearest, int(round(self.fill_gaps_deg / 360.0 * bins)))
            # thận trọng: mỗi hướng lấy tầm ngắn nhất của nó và 2 hướng kề → vùng trống không lọt qua mép vật cản
            nearest = np.minimum(nearest, np.minimum(np.roll(nearest, 1), np.roll(nearest, -1)))
            gx = (np.arange(n) + 0.5) * res + ox - rx
            gy = (np.arange(n) + 0.5) * res + oy - ry
            GX, GY = np.meshgrid(gx, gy)
            r = np.hypot(GX, GY).ravel()
            b = ((np.arctan2(GY, GX).ravel() + math.pi) / (2 * math.pi) * bins).astype(np.int64) % bins
            nb = nearest[b]
            grid[np.isfinite(nb) & (r < nb - 2 * res)] = 0     # hướng không thấy điểm nào → giữ "chưa biết"
        grid[occupied] = 100
        self.build_s += time.perf_counter() - t_build

        msg = OccupancyGrid()
        msg.header.stamp = self.last_stamp
        msg.header.frame_id = self.map_frame
        msg.info.map_load_time = self.last_stamp
        msg.info.resolution = float(res)
        msg.info.width = n
        msg.info.height = n
        msg.info.origin.position.x = float(ox)
        msg.info.origin.position.y = float(oy)
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', grid.tobytes())
        self.pub.publish(msg)
        self.publish_count += 1


def main():
    """Chạy node tới khi Ctrl+C."""
    rclpy.init()
    node = LocalMapPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.stop_tf()
        except Exception:     # đang tắt: context có thể đã đóng
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
