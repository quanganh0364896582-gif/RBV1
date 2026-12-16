#!/usr/bin/env python3
"""
GHÉP 2 LiDAR UNITREE L2 THÀNH 1 ĐÁM MÂY CHO FAST-LIO  [tự viết]
FAST-LIO chỉ nhận MỘT topic LiDAR. Node này đưa điểm của LiDAR sau về khung LiDAR trước và GIỮ thời gian từng điểm
(trường time, giây) để FAST-LIO vẫn sửa méo đúng:
  - mỗi gói LiDAR trước được ghép với gói LiDAR sau có giờ gần nhất (lệch < nửa chu kỳ quét);
  - giờ của gói ra = giờ sớm hơn trong 2 gói; time của từng điểm cộng thêm độ lệch giờ → luôn ≥ 0;
  - điểm sắp theo time (FAST-LIO coi điểm cuối có time > 0 là "có thời gian từng điểm").
Định dạng điểm giữ nguyên như L2: x y z intensity time (float32) ring (uint16), 22 byte/điểm.
Tham số:
  front_topic, rear_topic, out_topic
  tf_front, tf_rear : [x, y, z, roll, pitch, yaw] của từng LiDAR so với base_link (lấy từ yaml)
  max_dt            : lệch giờ tối đa để ghép (giây, mặc định 0.05)
  range_scale_front, range_scale_rear : hệ số hiệu chỉnh cự ly của từng LiDAR (nhân x y z trong khung chính LiDAR đó,
                      mặc định 1.0 = không đổi). Bù bản đồ bị ngắn khi robot chạy (đo bằng hàng cột sảnh tầng 1, 2026-12-05).
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

DT = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'time', 'ring'],
               'formats': ['<f4', '<f4', '<f4', '<f4', '<f4', '<u2'],
               'offsets': [0, 4, 8, 12, 16, 20], 'itemsize': 22})


def pose_to_matrix(t):
    """Ma trận 4×4 từ [x, y, z, roll, pitch, yaw] (R = Rz·Ry·Rx, quy ước ROS)."""
    x, y, z, r, p, yw = t
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yw), math.sin(yw)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


def stamp(m):
    """Giờ header của gói (giây, số thực)."""
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def to_arr(m):
    """Gói PointCloud2 của L2 → mảng numpy (x y z intensity time ring); báo lỗi nếu khác định dạng L2."""
    if m.point_step != 22:
        raise RuntimeError('point_step %d differs from the Unitree L2 format (22)' % m.point_step)
    return np.frombuffer(bytes(m.data), DT, m.width * m.height)


class DualLidarMerger(Node):
    """Node ROS 2: ghép LiDAR sau vào khung LiDAR trước, phát out_topic cho FAST-LIO2."""
    def __init__(self):
        """Đọc tham số, tính phép đổi khung LiDAR sau → LiDAR trước, đăng ký 2 topic LiDAR."""
        super().__init__('dual_lidar_merger')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.out = self.create_publisher(PointCloud2, p('out_topic', '/lidar_lio/points'), 10)
        T = np.linalg.inv(pose_to_matrix(p('tf_front', [0.0] * 6))) @ pose_to_matrix(p('tf_rear', [0.0] * 6))   # khung sau → khung trước
        self.R, self.t = T[:3, :3].astype(np.float32), T[:3, 3].astype(np.float32)
        self.max_dt = p('max_dt', 0.05)
        self.k_front = float(p('range_scale_front', 1.0))
        self.k_rear = float(p('range_scale_rear', 1.0))
        self.rear = deque(maxlen=10)
        self.pending_front = deque()   # gói LiDAR trước đang chờ ghép
        self.create_subscription(PointCloud2, p('rear_topic', '/lidar_rear/points'), self.cb_rear, 20)
        self.create_subscription(PointCloud2, p('front_topic', '/lidar_front/points'), self.cb_front, 20)
        self.n = self.n_merged = 0

    def cb_rear(self, m):
        """Nhận gói LiDAR sau: cất vào hàng đợi (10 gói gần nhất) rồi thử ghép."""
        self.rear.append(m)
        self.try_merge()

    def cb_front(self, m):
        """Nhận gói LiDAR trước: xếp hàng chờ ghép."""
        self.pending_front.append(m)
        self.try_merge()

    def try_merge(self):
        """Ghép từng gói LiDAR trước với gói LiDAR sau gần giờ nhất (lệch ≤ max_dt); chưa có gói sau mới hơn thì chờ (tối đa 3 gói)."""
        while self.pending_front:
            f = self.pending_front[0]
            tf = stamp(f)
            # chờ tới khi đã thấy gói LiDAR sau mới hơn gói trước này (hoặc đã dồn > 3 gói thì thôi chờ)
            if not (self.rear and stamp(self.rear[-1]) >= tf) and len(self.pending_front) <= 3:
                return
            self.pending_front.popleft()
            r = min(self.rear, key=lambda m: abs(stamp(m) - tf), default=None)
            if r is not None and abs(stamp(r) - tf) > self.max_dt:
                r = None
            self.publish_merged(f, r)

    def publish_merged(self, f, r):
        """Đổi điểm LiDAR sau (r) sang khung LiDAR trước, chỉnh time từng điểm theo giờ chung, sắp theo time rồi phát. r = None: chỉ phát LiDAR trước (f)."""
        a = to_arr(f).copy()
        if self.k_front != 1.0:
            for c in 'xyz':
                a[c] *= np.float32(self.k_front)
        t0 = tf = stamp(f)
        out_stamp = f.header.stamp
        if r is not None:
            b = to_arr(r).copy()
            if self.k_rear != 1.0:
                for c in 'xyz':
                    b[c] *= np.float32(self.k_rear)
            tr = stamp(r)
            xyz = np.stack([b['x'], b['y'], b['z']], 1) @ self.R.T + self.t
            b['x'], b['y'], b['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
            t0 = min(tf, tr)
            a['time'] += np.float32(tf - t0)
            b['time'] += np.float32(tr - t0)
            if tr < tf:
                out_stamp = r.header.stamp
            a = np.concatenate([a, b])
            self.n_merged += 1
        a = a[np.argsort(a['time'], kind='stable')]
        m = PointCloud2()
        m.header.stamp = out_stamp
        m.header.frame_id = f.header.frame_id
        m.height, m.width = 1, len(a)
        m.fields = [PointField(name=n, offset=o, datatype=d, count=1) for n, o, d in
                    [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('time', 16, 7), ('ring', 20, 4)]]
        m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 22, 22 * len(a), True
        m.data = a.tobytes()
        self.out.publish(m)
        self.n += 1
        if self.n % 600 == 1:
            self.get_logger().info('Published %d clouds, %d merged with the rear LiDAR, %d points/cloud'
                                   % (self.n, self.n_merged, len(a)))


def main():
    """Chạy node tới khi Ctrl+C / launch tắt."""
    rclpy.init()
    try:
        rclpy.spin(DualLidarMerger())
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C / launch tắt: thoát êm, không in lỗi
        pass
    except Exception:          # (2026-10-21) Ctrl+C đúng lúc rclpy tạo wait set → RCLError "context is not valid"
        if rclpy.ok():         # đang chạy thật mà lỗi → vẫn báo
            raise


if __name__ == '__main__':
    main()
