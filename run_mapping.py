#!/usr/bin/env python3
"""RBV1 – VẼ BẢN ĐỒ (SLAM): FAST-LIO2 + RTAB-Map.

  python3 run_mapping.py                 robot thật: cho robot đi khắp khu vực, xong bấm Ctrl+C MỘT lần (bản đồ tự lưu)
  python3 run_mapping.py --bag <bag>     data có sẵn: phát xong tự lưu
  python3 run_mapping.py --help          mọi tuỳ chọn

Kết quả: ~/RBV1_output/maps/<ngày_giờ>/ (rtabmap.db, map.pgm, map.yaml, start_pose.txt, range_scale.txt, optimized_trajectory.txt). Xem README.md.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'src', 'pipeline'))
import launcher  # noqa: E402

if __name__ == '__main__':
    sys.exit(launcher.main('mapping'))
