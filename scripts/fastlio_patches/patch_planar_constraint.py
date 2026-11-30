#!/usr/bin/env python3
"""[tự viết – điều chỉnh code GitHub hku-mars/FAST_LIO nhánh ROS2, 2026-10-16]
Thêm tuỳ chọn ÉP MẶT PHẲNG cho robot chạy trên sàn phẳng (tham số mapping.ep_mat_phang, mặc định TẮT = như bản gốc).

Vì sao: LiDAR Unitree L2 lắp ngửa chỉ thấy TRẦN, không thấy sàn → FAST-LIO không đo được độ cao z; đi qua khu trần cao/thấp
khác nhau nó hiểu nhầm là robot lên/xuống, z trôi tới ±6 m rồi phân kỳ (newdata2, giây 1060–1216).
Cách làm: sau MỖI lần cập nhật vị trí (mỗi lần quét), giữ nguyên x, y và góc quay trái/phải (yaw); đặt z = 0, vận tốc đứng = 0,
bỏ nghiêng (roll = pitch = 0, tính theo khung lúc khởi động – IMU nằm ngang); đặt độ bất định của 4 thông số đó về gần 0 để
bộ lọc Kalman coi chúng là chắc chắn. Không dùng được khi robot đi dốc/cầu thang.

Dùng:  python3 scripts/fastlio_patches/patch_planar_constraint.py <đường dẫn src/laserMapping.cpp>   (chạy lại nhiều lần vẫn an toàn)
"""
import sys

p = sys.argv[1]
s = open(p, encoding='utf-8').read()
DAU = 'VKIST_EP_MAT_PHANG'
if DAU in s:
    print('đã vá ép mặt phẳng từ trước:', p)
    sys.exit(0)


def insert_code(s, moc, them, sau=True, lan=1):
    """Chèn 'them' ngay sau (hoặc trước) lần xuất hiện thứ 'lan' của 'moc'; không thấy mốc thì báo lỗi."""
    i = -1
    for _ in range(lan):
        i = s.find(moc, i + 1)
        if i < 0:
            sys.exit('LỖI: không thấy chỗ cần sửa trong %s: %r (bản FAST-LIO khác bản đã thử a4743b09?)' % (p, moc))
    j = i + len(moc) if sau else i
    return s[:j] + them + s[j:]


# 1) biến bật/tắt (biến toàn cục, cạnh các biến trạng thái khác)
s = insert_code(s, 'V3D euler_cur;', '\nbool ep_mat_phang = false;   // %s: ép robot chạy trên mặt phẳng (tham số mapping.ep_mat_phang)' % DAU)
# 2) tham số ROS
s = insert_code(s, 'this->declare_parameter<bool>("pcd_save.pcd_save_en", false);',
         '\n        this->declare_parameter<bool>("mapping.ep_mat_phang", false);   // ' + DAU)
s = insert_code(s, 'this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);',
         '\n        this->get_parameter_or<bool>("mapping.ep_mat_phang", ep_mat_phang, false);   // ' + DAU +
         '\n        RCLCPP_INFO(this->get_logger(), "ep_mat_phang %d (1 = robot tren mat phang: z = 0, khong nghieng)", ep_mat_phang);')
# 3) sau bước cập nhật vị trí của mỗi lần quét
moc = 'kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);\n            state_point = kf.get_x();'
s = insert_code(s, moc, '''
            if (ep_mat_phang)   // ''' + DAU + '''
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
open(p, 'w', encoding='utf-8', newline='\n').write(s)
print('đã vá ép mặt phẳng:', p)
