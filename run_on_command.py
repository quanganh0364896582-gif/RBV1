#!/usr/bin/env python3
"""RBV1 – VẼ BẢN ĐỒ / ĐỊNH VỊ THEO LỆNH TRÊN TOPIC /cmd_in (HMI của bên điều khiển robot).

  python3 run_on_command.py                      nghe /cmd_in: SLAM → vẽ bản đồ, STOP → dừng + lưu, AUTO → định vị
                                                 tại original_poss; tên bản đồ MỚI từ /map_name (SLAM),
                                                 bản đồ định vị từ /selected_map (AUTO); phát /map sau STOP
  python3 run_on_command.py --no-display         tuỳ chọn khác được chuyển cho run_mapping.py / run_localization.py
  python3 run_on_command.py --source ~/ws/install/setup.bash    khi gói tin của /cmd_in nằm trong workspace riêng
  python3 run_on_command.py --help               mọi tuỳ chọn

Mỗi lượt SLAM → STOP lưu 1 bản đồ ở ~/RBV1_output/maps/<tên hoặc ngày_giờ>/. Xem docs/HMI_COMMANDS.md.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'src', 'pipeline'))
import command_listener  # noqa: E402

if __name__ == '__main__':
    sys.exit(command_listener.main())
