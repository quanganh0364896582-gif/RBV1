#!/usr/bin/env python3
"""[tự viết – điều chỉnh code GitHub hku-mars/FAST_LIO nhánh ROS2 (a4743b09) + ikd-Tree đi kèm, 2026-10-22]
Hai chỗ sửa cho FAST-LIO NHẸ hơn trên máy robot yếu. Chạy lại nhiều lần vẫn an toàn.

1) include/ikd-Tree/ikd_Tree.cpp – luồng phụ "dựng lại cây" (multi_thread_rebuild) tự thức dậy mỗi 100 µs
   (10.000 lần/giây) chỉ để xem có việc không → tốn ~10 % một nhân CPU kể cả khi rảnh. Đổi thành 1 ms: việc dựng lại
   cây bắt đầu chậm hơn tối đa 1 ms, trong khi 2 lần quét LiDAR cách nhau 83 ms → KHÔNG đổi kết quả tính.
2) src/laserMapping.cpp – tham số mới publish.vkist_body_xyzi (mặc định false = như bản gốc). Bật thì:
   - /cloud_registered_body (đám điểm mỗi lần quét, ĐÃ SỬA MÉO bằng IMU, khung body) chỉ còn x y z intensity.
     Bản gốc kèm normal_x/y/z = 0 (không phải pháp tuyến thật): RTAB-Map sẽ hiểu là pháp tuyến → khớp ICP sai.
   - không phát /cloud_registered (khung thế giới, không ai dùng) – trừ khi bật lưu pcd.
   RTAB-Map nhận thẳng đám điểm này, thay cho 2 node lidar_deskewing + point_cloud_aggregator (làm trùng việc sửa méo).

Dùng:  python3 scripts/fastlio_patches/patch_lightweight.py <thư mục FAST_LIO>
"""
import os
import sys

DAU = 'VKIST_NHE'
goc = sys.argv[1]


def patch_file(ten, cac_cho):
    """Vá file "ten" của mã FAST-LIO bằng các cặp (chuỗi cũ, chuỗi mới); mỗi chuỗi cũ phải có đúng 1 lần. Đã vá (có dấu VKIST_NHE) thì bỏ qua."""
    p = os.path.join(goc, ten)
    s = open(p, encoding='utf-8').read()
    if DAU in s:
        print('đã vá nhẹ từ trước:', p)
        return
    for cu, moi in cac_cho:
        if s.count(cu) != 1:
            sys.exit('LỖI: chỗ cần sửa xuất hiện %d lần (phải đúng 1) trong %s: %r (bản FAST-LIO khác bản đã thử a4743b09?)'
                     % (s.count(cu), p, cu))
        s = s.replace(cu, moi)
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
    print('đã vá nhẹ:', p)


# 1) luồng phụ ikd-Tree
patch_file(os.path.join('include', 'ikd-Tree', 'ikd_Tree.cpp'), [(
    '        pthread_mutex_unlock(&termination_flag_mutex_lock);\n        usleep(100);\n',
    '        pthread_mutex_unlock(&termination_flag_mutex_lock);\n'
    '        usleep(1000);   // %s: 100 µs → 1 ms (bớt thức dậy 10 lần, không đổi kết quả)\n' % DAU)])

# 2) đám điểm đã sửa méo cho RTAB-Map
patch_file(os.path.join('src', 'laserMapping.cpp'), [
    ('bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;',
     'bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;\n'
     'bool   vkist_body_xyzi = false;   // %s: /cloud_registered_body chỉ x y z intensity, không phát /cloud_registered' % DAU),
    ('this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);',
     'this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);\n'
     '        this->declare_parameter<bool>("publish.vkist_body_xyzi", false);   // ' + DAU),
    ('this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);',
     'this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);\n'
     '        this->get_parameter_or<bool>("publish.vkist_body_xyzi", vkist_body_xyzi, false);   // ' + DAU + '\n'
     '        RCLCPP_INFO(this->get_logger(), "vkist_body_xyzi %d (1 = cloud_registered_body chi x y z intensity)", '
     'vkist_body_xyzi);'),
    ('    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);\n',
     '    if (vkist_body_xyzi)   // ' + DAU + ': bỏ normal_x/y/z (= 0, không phải pháp tuyến thật) và curvature\n'
     '    {\n'
     '        pcl::PointCloud<pcl::PointXYZI> xyzi;\n'
     '        xyzi.resize(size);\n'
     '        for (int i = 0; i < size; i++)\n'
     '        {\n'
     '            const PointType & p = laserCloudIMUBody->points[i];\n'
     '            xyzi.points[i].x = p.x;\n'
     '            xyzi.points[i].y = p.y;\n'
     '            xyzi.points[i].z = p.z;\n'
     '            xyzi.points[i].intensity = p.intensity;\n'
     '        }\n'
     '        pcl::toROSMsg(xyzi, laserCloudmsg);\n'
     '    }\n'
     '    else\n'
     '        pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);\n'),
    ('            if (scan_pub_en)      publish_frame_world(pubLaserCloudFull_);',
     '            if (scan_pub_en && (!vkist_body_xyzi || pcd_save_en))      publish_frame_world(pubLaserCloudFull_);   // '
     + DAU),
])
