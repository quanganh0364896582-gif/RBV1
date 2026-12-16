#!/usr/bin/env python3
"""[tự viết – điều chỉnh code GitHub hku-mars/FAST_LIO nhánh ROS2, 2026-10-16]
Thêm tuỳ chọn ÉP MẶT PHẲNG cho robot chạy trên sàn phẳng (tham số ROS mapping.ep_mat_phang, mặc định TẮT = như bản gốc;
trong file cấu hình RBV1 là lio.fastlio.mapping.planar_constraint, launch tự đổi sang tên tham số này).

Vì sao: LiDAR Unitree L2 lắp ngửa chỉ thấy TRẦN, không thấy sàn → FAST-LIO không đo được độ cao z; đi qua khu trần cao/thấp
khác nhau nó hiểu nhầm là robot lên/xuống, z trôi tới ±6 m rồi phân kỳ (newdata2, giây 1060–1216).
Cách làm: sau MỖI lần cập nhật vị trí (mỗi lần quét), giữ nguyên x, y và góc quay trái/phải (yaw); đặt z = 0, vận tốc đứng = 0,
bỏ nghiêng (roll = pitch = 0, tính theo khung lúc khởi động – IMU nằm ngang); đặt độ bất định của 4 thông số đó về gần 0 để
bộ lọc Kalman coi chúng là chắc chắn. Không dùng được khi robot đi dốc/cầu thang.
Tên tham số ROS (mapping.ep_mat_phang) và dấu đã vá (VKIST_EP_MAT_PHANG) GIỮ NGUYÊN như bản đã build trên robot:
~/vkist_ws dùng chung với gói goi_nhom_dien_tu, đổi tên sẽ phải build lại FAST-LIO và có thể bị vá chồng 2 lần.

Dùng:  python3 scripts/fastlio_patches/patch_planar_constraint.py <đường dẫn src/laserMapping.cpp>   (chạy lại nhiều lần vẫn an toàn)
"""
import sys

path = sys.argv[1]
source = open(path, encoding='utf-8').read()
MARKER = 'VKIST_EP_MAT_PHANG'          # dấu "đã vá" trong mã nguồn (giữ nguyên, xem trên)
PARAM = 'mapping.ep_mat_phang'         # tên tham số ROS đã biên dịch (giữ nguyên, xem trên)
if MARKER in source:
    print('planar-constraint patch already applied:', path)
    sys.exit(0)


def insert_code(text, anchor, code, after=True, occurrence=1):
    """Chèn 'code' ngay sau (hoặc trước) lần xuất hiện thứ 'occurrence' của 'anchor'; không thấy mốc thì báo lỗi."""
    i = -1
    for _ in range(occurrence):
        i = text.find(anchor, i + 1)
        if i < 0:
            sys.exit('ERROR: patch location not found in %s: %r (FAST-LIO version differs from the tested a4743b09?)'
                     % (path, anchor))
    j = i + len(anchor) if after else i
    return text[:j] + code + text[j:]


# 1) biến bật/tắt (biến toàn cục, cạnh các biến trạng thái khác)
source = insert_code(source, 'V3D euler_cur;',
                     '\nbool planar_constraint = false;   // %s: ép robot chạy trên mặt phẳng (tham số %s)' % (MARKER, PARAM))
# 2) tham số ROS
source = insert_code(source, 'this->declare_parameter<bool>("pcd_save.pcd_save_en", false);',
                     '\n        this->declare_parameter<bool>("%s", false);   // %s' % (PARAM, MARKER))
source = insert_code(source, 'this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);',
                     '\n        this->get_parameter_or<bool>("%s", planar_constraint, false);   // %s' % (PARAM, MARKER) +
                     '\n        RCLCPP_INFO(this->get_logger(), "planar_constraint (%s) %%d (1 = robot on a plane: z = 0, '
                     'no tilt)", planar_constraint);' % PARAM)
# 3) sau bước cập nhật vị trí của mỗi lần quét
anchor = 'kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);\n            state_point = kf.get_x();'
source = insert_code(source, anchor, '''
            if (planar_constraint)   // ''' + MARKER + '''
            {
                // giữ x, y, góc quay trái/phải; z = 0, vận tốc đứng = 0, không nghiêng
                state_ikfom s_ = kf.get_x();
                M3D R_ = s_.rot.toRotationMatrix();
                s_.rot = SO3(Eigen::AngleAxisd(atan2(R_(1, 0), R_(0, 0)), V3D::UnitZ()));
                s_.pos(2) = 0.0;
                s_.vel(2) = 0.0;
                kf.change_x(s_);
                // độ bất định: vị trí z (2), nghiêng quanh trục x, y của thân (3, 4), vận tốc z (14) ≈ 0
                auto P_ = kf.get_P();
                for (int k : {2, 3, 4, 14}) { P_.row(k).setZero(); P_.col(k).setZero(); P_(k, k) = 1e-6; }
                kf.change_P(P_);
                state_point = kf.get_x();
            }''')
open(path, 'w', encoding='utf-8', newline='\n').write(source)
print('planar-constraint patch applied:', path)
