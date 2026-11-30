#!/usr/bin/env python3
"""
FASTLIO ODOM RELAY – đầu vào vị trí cho bộ lọc EKF phát /odom   [tự viết, rclpy]

FAST-LIO2 (GitHub hku-mars/FAST_LIO) phát /Odometry = vị trí khung "body" (= khung IMU) trong khung camera_init.
robot_localization ekf_node (GitHub cra-ros-pkg/robot_localization) KHÔNG tự đổi vị trí từ child_frame_id (body)
sang base_link, nên node này đổi trước rồi chuyển cho ekf_node. Mỗi gói FAST-LIO2 → 1 gói ra, không dự đoán:
  - T(camera_init → base_link) = T(camera_init → body) · T(body → base_link)
  - covariance đổi về thứ tự chuẩn ROS (x y z roll pitch yaw); FAST-LIO2 ghi góc quay trước, vị trí sau.
ekf_node tự đổi khung camera_init → map bằng TF của RTAB-Map, ghép con quay IMU và phát /odom.

Tham số: input (/Odometry), output, base_frame (base_link), body_to_base [x, y, z, roll, pitch, yaw],
         min_variance (phương sai nhỏ nhất trên đường chéo, mặc định 1e-6).
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# thứ tự covariance FAST-LIO2 (góc quay 0-2, vị trí 3-5) → chuẩn ROS (vị trí 0-2, góc quay 3-5)
FASTLIO_TO_ROS_ORDER = [3, 4, 5, 0, 1, 2]


def transform_from_xyzrpy(x, y, z, roll, pitch, yaw):
    """Ma trận 4×4 từ vị trí + góc roll pitch yaw (rad), quy ước ROS R = Rz·Ry·Rx."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


def rotation_from_quaternion(q):
    """Quaternion → ma trận quay 3×3."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quaternion_from_rotation(R):
    """Ma trận quay 3×3 → quaternion (x, y, z, w) đã chuẩn hoá."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    return x / n, y / n, z / n, w / n


class FastLioOdomRelay(Node):
    """Nghe /Odometry của FAST-LIO2, đổi sang khung base_link, phát cho ekf_node."""

    def __init__(self):
        super().__init__('fastlio_odom_relay')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.base_frame = param('base_frame', 'base_link')
        self.T_body_base = transform_from_xyzrpy(*[float(v) for v in param('body_to_base', [0.0] * 6)])
        self.min_variance = float(param('min_variance', 1e-6))
        self.pub = self.create_publisher(Odometry, param('output', '/_vkist/odom_ekf/input'), 20)
        self.create_subscription(Odometry, param('input', '/Odometry'), self.on_odometry, 20)

    def on_odometry(self, msg):
        """Mỗi gói FAST-LIO2 → 1 gói vị trí base_link (cùng giờ, cùng khung gốc camera_init)."""
        T = np.eye(4)
        T[:3, :3] = rotation_from_quaternion(msg.pose.pose.orientation)
        p = msg.pose.pose.position
        T[:3, 3] = [p.x, p.y, p.z]
        T = T @ self.T_body_base

        out = Odometry()
        out.header = msg.header
        out.child_frame_id = self.base_frame
        pos, ori = out.pose.pose.position, out.pose.pose.orientation
        pos.x, pos.y, pos.z = (float(v) for v in T[:3, 3])
        ori.x, ori.y, ori.z, ori.w = quaternion_from_rotation(T[:3, :3])
        C = np.array(msg.pose.covariance, dtype=float).reshape(6, 6)[np.ix_(FASTLIO_TO_ROS_ORDER, FASTLIO_TO_ROS_ORDER)]
        np.fill_diagonal(C, np.maximum(np.diag(C), self.min_variance))
        out.pose.covariance = [float(v) for v in C.reshape(-1)]
        self.pub.publish(out)


def main():
    """Điểm vào: chạy node tới khi launch tắt / Ctrl+C."""
    rclpy.init()
    node = FastLioOdomRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
