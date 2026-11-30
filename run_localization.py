#!/usr/bin/env python3
"""RBV1 – ĐỊNH VỊ trên bản đồ đã vẽ: FAST-LIO2 + RTAB-Map. Phát /odom (25 Hz, robot_localization) và /map cho planner.

  python3 run_localization.py                        bản đồ MỚI NHẤT đã vẽ, robot đặt ở chỗ xuất phát của bản đồ
  python3 run_localization.py --map vkist_floor2     bản đồ toà VKIST tầng 2 có sẵn trong gói
  python3 run_localization.py X Y YAW                robot đặt chỗ khác (mét, mét, độ trên bản đồ)
  python3 run_localization.py --help                 mọi tuỳ chọn
Ctrl+C MỘT lần để dừng. Xem README.md.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'src', 'pipeline'))
import launcher  # noqa: E402

if __name__ == '__main__':
    sys.exit(launcher.main('localization'))
