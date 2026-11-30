#!/usr/bin/env python3
"""
MÀN HÌNH XEM BẢN ĐỒ TRỰC TIẾP – cửa sổ riêng trên màn hình robot (không RViz, không trình duyệt)
  [tự viết – rclpy + Qt (python_qt_binding / PyQt5) có sẵn trong ROS 2 Jazzy bản desktop, không cài thêm]
  Nghe 2 topic chuẩn ROS 2:
    /map  (nav_msgs/OccupancyGrid, ~1 lần/giây khi vẽ bản đồ)
    /odom (nav_msgs/Odometry, 25 lần/giây (robot_localization), khung map → base_link khi lio.odom_tren_ban_do: true)
  và vẽ 30 khung/giây (tham số khung_hinh): bản đồ mới hiện dần (chuyển mờ 0,8 s), robot trượt mượt (nội suy,
  trễ 0,25 s), quỹ đạo, lưới 1 m, số liệu (v, ω, quãng đường, thời gian, kích thước bản đồ, diện tích đã quét).
  NHẸ (2026-10-22, robot yếu: bản cũ vẽ lại cả bản đồ + lưới + quỹ đạo 60 lần/giây ≈ 0,8 nhân CPU): bản đồ + lưới +
  quỹ đạo vẽ MỘT LẦN vào ảnh đệm gấp đôi cửa sổ; mỗi khung chỉ dời ảnh đệm rồi vẽ robot + số liệu. Ảnh đệm vẽ lại khi
  có /map mới, đổi xoay / phóng / sáng-tối / bật-tắt quỹ đạo, hoặc khi robot đi gần ra mép ảnh đệm.
  MƯỢT VỚI BẢN ĐỒ LỚN (2026-10-24, newdata2 3201 × 2100 ô, quỹ đạo 8.000 điểm: bấm "Toàn cảnh" làm ảnh đệm vẽ lại
  102 lần trong 4 s, mỗi lần ~49 ms → giật): đang phóng/thu thì dùng tạm ảnh đệm cũ vẽ co giãn, chỉ vẽ lại khi lệch tỉ lệ
  quá 2 lần, hết phủ cửa sổ hoặc phóng xong; quỹ đạo bớt điểm khi nhìn xa; /map đổi sang ảnh bằng 1 lần tra bảng.
Chạy (cùng ROS_DOMAIN_ID với RTAB-Map):
  python3 src/nodes/map_viewer.py [--ros-args -p xoay:=-18 -p toan_man_hinh:=true -p quy_dao:=false -p khung_hinh:=30
                     -p map_topic:=/map -p odom_topic:=/odom]
  hoặc tự mở cùng pipeline:  python3 run_mapping.py | python3 run_localization.py
Phím: T theo robot · A toàn cảnh · Q/E xoay · V bật/tắt quỹ đạo · L sáng/tối · F11 toàn màn hình · Esc thoát toàn màn hình
Chuột: kéo = di chuyển bản đồ, cuộn = phóng to/thu nhỏ
"""
import math
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

try:
    from python_qt_binding import QtCore, QtGui, QtWidgets
except ImportError:
    from PyQt5 import QtCore, QtGui, QtWidgets
Qt = QtCore.Qt

TRE = 0.25                     # vẽ chậm 0,25 s so với dữ liệu để luôn có 2 điểm mà nội suy
CHUYEN_MO = 0.8                # giây chuyển mờ sang bản đồ mới
MAU = {   # nen, chua_biet (trong suốt → thấy nền), trong, vat_can, robot, vet, chu, phu, the, luoi
    'toi': dict(nen='#0b1220', trong='#1c2840', vat_can='#e2e8f0', robot='#f87171', vet='#60a5fa',
                chu='#e2e8f0', phu='#94a3b8', the=(17, 24, 39, 230), luoi=(226, 232, 240, 14)),
    'sang': dict(nen='#e9edf2', trong='#ffffff', vat_can='#1f2937', robot='#ef4444', vet='#2563eb',
                 chu='#0f172a', phu='#64748b', the=(255, 255, 255, 235), luoi=(15, 23, 42, 16)),
}


CAP_THU_NHO = 1024     # bản đồ to hơn số điểm ảnh này thì làm thêm bản thu nhỏ ×2, ×4… để vẽ khi xem xa
MA_O = np.zeros(256, np.uint8)     # giá trị ô (int8 đọc như uint8) → mã ô: 0..64 trống (1), 65..127 vật cản (2),
MA_O[0:65] = 1                     # 128..255 (tức −1 … −128, chưa biết) → 0
MA_O[65:128] = 2
DIEM_VET = 3.0         # quỹ đạo trong ảnh đệm: giữ 1 điểm mỗi ~3 điểm ảnh màn hình (điểm gốc cách nhau 10 cm)


def _codes_to_qimage(ma, mau):
    """Mảng mã ô (0 chưa biết, 1 trống, 2 vật cản) → QImage ARGB32 (bản sao riêng)."""
    bang = np.array([0, QtGui.QColor(mau['trong']).rgba(), QtGui.QColor(mau['vat_can']).rgba()], np.uint32)
    px = np.ascontiguousarray(bang[ma])
    h, w = ma.shape
    return QtGui.QImage(px.data, w, h, 4 * w, QtGui.QImage.Format_ARGB32_Premultiplied).copy()


def make_map_layers(m, mau, chu_de=''):
    """OccupancyGrid → các QImage (mỗi ô = 1 điểm ảnh, kèm bản thu nhỏ). Hàng 0 của dữ liệu = đáy bản đồ (y nhỏ nhất).
    Dùng numpy (bản đồ 100 × 100 m = 4 triệu ô đổi trong vài chục ms); gọi ở luồng ROS để cửa sổ không bị khựng."""
    w, h = m.info.width, m.info.height
    ma = MA_O[np.frombuffer(m.data, dtype=np.uint8).reshape(h, w)]   # -1 chưa biết, 0..100 xác suất → mã ô (1 lần tra)
    da_biet = int(np.count_nonzero(ma))                          # số ô đã quét
    muc = [(1, ma)]                                              # (hệ số thu nhỏ, mảng mã ô)
    while max(muc[-1][1].shape) > CAP_THU_NHO:                   # thu nhỏ 2×2 → 1, ưu tiên vật cản > trống > chưa biết
        k, a = muc[-1]
        a = np.pad(a, ((0, a.shape[0] % 2), (0, a.shape[1] % 2)))   # cạnh lẻ → thêm 1 hàng/cột "chưa biết"
        muc.append((k * 2, np.maximum(np.maximum(a[0::2, 0::2], a[0::2, 1::2]),   # 4 lát xen kẽ: nhanh ~10× reshape+max
                                      np.maximum(a[1::2, 0::2], a[1::2, 1::2]))))
    q = m.info.origin.orientation
    return dict(muc=[(k, _codes_to_qimage(a, mau)) for k, a in muc], muc_ma=muc, chu_de=chu_de,
                ox=m.info.origin.position.x, oy=m.info.origin.position.y,
                oyaw=2 * math.atan2(q.z, q.w), w=w, h=h, res=m.info.resolution,
                da_biet=da_biet, frame=m.header.frame_id)


class RosListener(Node):
    """Node ROS 2: nhận /map và /odom, cất vào chỗ chung cho cửa sổ đọc."""

    def __init__(self):
        """Đọc tham số cửa sổ, đăng ký /map (RELIABLE + TRANSIENT_LOCAL) và /odom."""
        super().__init__('map_viewer')
        tu_do = ParameterDescriptor(dynamic_typing=True)          # xoay:=-18 (số nguyên) hay -18.5 đều nhận
        p = lambda k, v: self.declare_parameter(k, v, tu_do).value
        self.xoay = float(p('xoay', 0.0))
        self.toan_man_hinh = bool(p('toan_man_hinh', False))
        self.quy_dao = bool(p('quy_dao', True))                    # mở cửa sổ với quỹ đạo bật hay tắt
        self.khung_hinh = max(5.0, float(p('khung_hinh', 30.0)))  # khung/giây (cũ 60; 30 đủ mượt, nhẹ gấp đôi)
        giu = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p('map_topic', '/map'), self.cb_map, giu)
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.cb_odom, 50)
        self.khoa = threading.Lock()
        self.map_moi = None          # bản đồ đã đổi sang ảnh, chưa đưa vào cửa sổ
        self.odom_moi = []           # các vị trí chưa đưa vào cửa sổ
        self.chu_de = 'toi'          # cửa sổ đặt lại khi đổi Sáng/Tối

    def cb_map(self, m):
        """Nhận /map: đổi sang ảnh ngay ở luồng ROS, cửa sổ lấy ở khung hình kế tiếp."""
        chu_de = self.chu_de
        L = make_map_layers(m, MAU[chu_de], chu_de)                 # làm ở luồng ROS, cửa sổ chỉ việc lấy ảnh
        with self.khoa:
            self.map_moi = L

    def cb_odom(self, m):
        """Nhận /odom: lấy x, y, góc, v, ω + giờ nhận, xếp hàng cho cửa sổ."""
        q = m.pose.pose.orientation
        d = dict(t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, frame=m.header.frame_id,
                 x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                 yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                 v=m.twist.twist.linear.x, w=m.twist.twist.angular.z, den=time.monotonic())
        with self.khoa:
            self.odom_moi.append(d)


class MapWindow(QtWidgets.QWidget):
    """Cửa sổ Qt: vẽ bản đồ + robot + quỹ đạo + số liệu; nút bấm, phím tắt, chuột."""
    def __init__(self, nghe):
        """Khởi tạo trạng thái vẽ (tỉ lệ, tâm nhìn, quỹ đạo, ảnh đệm), nút bấm và bộ hẹn giờ khung hình."""
        super().__init__()
        self.nghe = nghe
        self.setWindowTitle('Bản đồ robot – quét tới đâu hiện tới đó')
        self.resize(1280, 800)
        self.setMouseTracking(False)
        self.chu_de = 'toi'
        self.mau = MAU[self.chu_de]
        self.lop_cu = self.lop_moi = None
        self.luc_doi = 0.0
        self.odom = []               # bộ đệm vị trí để nội suy
        self.lech = None             # đồng hồ máy − đồng hồ dữ liệu (lọc mượt)
        self.vet = QtGui.QPolygonF()  # quỹ đạo (mét), giữ sẵn – không dựng lại mỗi khung
        self.quang, self.t0, self.cuoi = 0.0, None, None
        self.so_map = 0
        self.ty_le, self.ty_le_dich = 28.0, None        # điểm ảnh / mét
        self.tam, self.tam_dich = QtCore.QPointF(0, 0), None
        self.xoay = math.radians(nghe.xoay)
        self.theo, self.toan, self.hien_vet = True, False, nghe.quy_dao
        self.keo = None
        self.dem = self.dem_cu = None    # ảnh đệm bản đồ (lớp mới / lớp cũ lúc chuyển mờ)
        self.vet_duoi = QtGui.QPolygonF()  # phần quỹ đạo đi thêm SAU khi vẽ ảnh đệm (vẽ mỗi khung, ngắn)
        self.vet_thua = (None, None)       # (bước, số điểm) → quỹ đạo đã bớt điểm, khỏi dựng lại khi chưa đổi
        self._create_buttons()
        t = QtCore.QTimer(self)
        t.timeout.connect(self._on_tick)
        t.start(int(1000 / nghe.khung_hinh))

    # ---- nút bấm (góc trên phải) ----
    def _create_buttons(self):
        """Tạo hàng nút góc trên phải: Theo robot, Toàn cảnh, xoay, Quỹ đạo, Sáng/Tối, Toàn màn hình."""
        self.khung_nut = QtWidgets.QWidget(self)
        hang = QtWidgets.QHBoxLayout(self.khung_nut)
        hang.setContentsMargins(0, 0, 0, 0)
        hang.setSpacing(6)
        self.nut = {}
        for k, chu, viec in [('theo', 'Theo robot', lambda: self.set_view_mode(True, False)),
                             ('toan', 'Toàn cảnh', lambda: self.set_view_mode(False, True)),
                             ('xt', '⟲', lambda: self.rotate_view(-5)), ('xp', '⟳', lambda: self.rotate_view(5)),
                             ('vet', '', self.toggle_trajectory), ('cd', 'Sáng/Tối', self.toggle_theme),
                             ('tmh', 'Toàn màn hình', self.toggle_fullscreen)]:
            b = QtWidgets.QPushButton(chu, self.khung_nut)
            b.setFocusPolicy(Qt.NoFocus)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(viec)
            hang.addWidget(b)
            self.nut[k] = b
        self._style_buttons()

    def _style_buttons(self):
        """Tô màu nút theo giao diện sáng/tối, làm nổi nút đang bật."""
        m = self.mau
        r, g, b, a = m['the']
        thuong = ('QPushButton{background:rgba(%d,%d,%d,%d);color:%s;border:1px solid rgba(128,128,128,60);'
                  'border-radius:8px;padding:7px 12px;font-size:14px;}QPushButton:hover{border-color:%s;}'
                  % (r, g, b, a, m['chu'], m['vet']))
        bat = ('QPushButton{background:%s;color:white;border:1px solid transparent;border-radius:8px;'
               'padding:7px 12px;font-size:14px;}' % m['vet'])
        for k, n in self.nut.items():
            dang_bat = (k == 'theo' and self.theo) or (k == 'toan' and self.toan) or (k == 'vet' and self.hien_vet)
            n.setStyleSheet(bat if dang_bat else thuong)
        self.nut['vet'].setText('Quỹ đạo: Bật' if self.hien_vet else 'Quỹ đạo: Tắt')
        self.nut['vet'].setToolTip('Bật/tắt đường robot đã đi (phím V)')
        self.khung_nut.adjustSize()
        self._place_buttons()

    def _place_buttons(self):
        """Đặt hàng nút vào góc trên phải cửa sổ."""
        self.khung_nut.move(self.width() - self.khung_nut.width() - 14, 14)

    def resizeEvent(self, e):
        """Đổi cỡ cửa sổ: đặt lại nút; đang ở chế độ toàn cảnh thì vừa lại bản đồ."""
        self._place_buttons()
        if self.toan:
            self.fit_whole_map()

    # ---- điều khiển ----
    def set_view_mode(self, theo, toan):
        """Chế độ nhìn: theo robot (theo=True), toàn cảnh (toan=True) hoặc tự do (cả hai False)."""
        self.theo, self.toan = theo, toan
        if theo and self.ty_le_dich is None:
            self.ty_le_dich = 28.0
        if toan:
            self.fit_whole_map()
        self._style_buttons()

    def rotate_view(self, do):
        """Xoay bản đồ trên màn hình thêm "do" độ."""
        self.xoay += math.radians(do)
        if self.toan:
            self.fit_whole_map()

    def toggle_trajectory(self):
        """Bật/tắt vẽ quỹ đạo (phím V)."""
        self.hien_vet = not self.hien_vet
        self._style_buttons()

    def toggle_theme(self):
        """Đổi giao diện sáng/tối (phím L); tô lại bản đồ đang có theo màu mới."""
        self.chu_de = 'sang' if self.chu_de == 'toi' else 'toi'
        self.nghe.chu_de = self.chu_de
        self.mau = MAU[self.chu_de]
        if self.lop_moi:                             # tô lại bản đồ theo màu mới (mã ô đã có sẵn)
            L = dict(self.lop_moi)
            L['muc'] = [(k, _codes_to_qimage(a, self.mau)) for k, a in L['muc_ma']]
            L['chu_de'] = self.chu_de
            self.lop_moi, self.lop_cu = L, None
        self._style_buttons()

    def toggle_fullscreen(self):
        """Bật/tắt toàn màn hình (phím F11)."""
        self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def keyPressEvent(self, e):
        """Phím tắt: T theo robot, A toàn cảnh, Q/E xoay, V quỹ đạo, L sáng/tối, F11/Esc toàn màn hình."""
        k = e.key()
        if k == Qt.Key_T: self.set_view_mode(True, False)
        elif k == Qt.Key_A: self.set_view_mode(False, True)
        elif k == Qt.Key_Q: self.rotate_view(-5)
        elif k == Qt.Key_E: self.rotate_view(5)
        elif k == Qt.Key_V: self.toggle_trajectory()
        elif k == Qt.Key_L: self.toggle_theme()
        elif k == Qt.Key_F11: self.toggle_fullscreen()
        elif k == Qt.Key_Escape and self.isFullScreen(): self.showNormal()

    def mousePressEvent(self, e):
        """Bấm chuột: bắt đầu kéo bản đồ."""
        self.keo = e.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, e):
        """Nhả chuột: thôi kéo."""
        self.keo = None
        self.unsetCursor()

    def mouseMoveEvent(self, e):
        """Kéo chuột: dời tâm nhìn (chuyển sang chế độ tự do)."""
        if self.keo is None:
            return
        dx, dy = e.pos().x() - self.keo.x(), e.pos().y() - self.keo.y()
        self.keo = e.pos()
        c, n, s = math.cos(self.xoay), math.sin(self.xoay), self.ty_le
        # phép xoay + lật trục y là phép đối xứng → nghịch đảo của nó là chính nó
        self.tam = QtCore.QPointF(self.tam.x() - (c * dx - n * dy) / s, self.tam.y() - (-n * dx - c * dy) / s)
        self.tam_dich = QtCore.QPointF(self.tam)
        if self.theo or self.toan:
            self.set_view_mode(False, False)

    def wheelEvent(self, e):
        """Cuộn chuột: phóng to / thu nhỏ."""
        goc = e.angleDelta().y()
        self.ty_le_dich = max(1.0, min(400.0, (self.ty_le_dich or self.ty_le) * math.exp(goc * 0.0015)))
        if self.toan:
            self.set_view_mode(self.theo, False)

    def fit_whole_map(self):
        """Đặt tâm + tỉ lệ đích để cả bản đồ vừa cửa sổ (theo góc xoay hiện tại)."""
        L = self.lop_moi
        if not L:
            return
        r = L['res']
        goc = [(L['ox'], L['oy']), (L['ox'] + L['w'] * r, L['oy']),
               (L['ox'], L['oy'] + L['h'] * r), (L['ox'] + L['w'] * r, L['oy'] + L['h'] * r)]
        c, n = math.cos(self.xoay), math.sin(self.xoay)
        xs = [c * x - n * y for x, y in goc]
        ys = [n * x + c * y for x, y in goc]
        rong, cao = max(xs) - min(xs), max(ys) - min(ys)
        self.tam_dich = QtCore.QPointF(L['ox'] + L['w'] * r / 2, L['oy'] + L['h'] * r / 2)
        self.ty_le_dich = 0.9 * min(self.width() / rong, self.height() / cao)

    # ---- nhận dữ liệu từ ROS (mỗi khung) ----
    def _on_tick(self):
        """Mỗi khung hình: lấy /map, /odom mới từ luồng ROS, cộng quãng đường, rồi yêu cầu vẽ lại."""
        with self.nghe.khoa:
            m, self.nghe.map_moi = self.nghe.map_moi, None
            moi, self.nghe.odom_moi = self.nghe.odom_moi, []
        if m is not None:
            if m['chu_de'] != self.chu_de:           # vừa đổi Sáng/Tối trong lúc luồng ROS đang tô
                m['muc'] = [(k, _codes_to_qimage(a, self.mau)) for k, a in m['muc_ma']]
                m['chu_de'] = self.chu_de
            self.lop_cu, self.lop_moi = self.lop_moi, m
            self.dem_cu, self.dem = self.dem, None        # ảnh đệm cũ dùng cho lúc chuyển mờ
            self.luc_doi = time.monotonic()
            self.so_map += 1
            if self.toan:
                self.fit_whole_map()
        for d in moi:
            lech = d['den'] - d['t']
            self.lech = lech if self.lech is None else 0.97 * self.lech + 0.03 * lech
            if self.odom and d['t'] <= self.odom[-1]['t']:
                continue
            if self.odom:
                p = self.odom[-1]
                self.quang += math.hypot(d['x'] - p['x'], d['y'] - p['y'])
            if self.t0 is None:
                self.t0 = d['t']
            self.odom.append(d)
            self.cuoi = d
        del self.odom[:-400]
        self.update()

    def pose_at(self, t):
        """Vị trí robot tại thời điểm t (nội suy tuyến tính, góc theo đường ngắn nhất)."""
        o = self.odom
        if not o:
            return None
        if t <= o[0]['t']:
            return o[0]
        if t >= o[-1]['t']:
            return o[-1]
        i = len(o) - 1
        while i > 0 and o[i - 1]['t'] > t:
            i -= 1
        a, b = o[i - 1], o[i]
        u = (t - a['t']) / (b['t'] - a['t'])
        dy = math.atan2(math.sin(b['yaw'] - a['yaw']), math.cos(b['yaw'] - a['yaw']))
        return dict(x=a['x'] + u * (b['x'] - a['x']), y=a['y'] + u * (b['y'] - a['y']), yaw=a['yaw'] + u * dy)

    def world_to_screen(self):
        """Thế giới (mét, y hướng lên) → màn hình (điểm ảnh, y hướng xuống), có xoay."""
        s, c, n = self.ty_le, math.cos(self.xoay), math.sin(self.xoay)
        a, b, cc, d = s * c, -s * n, -s * n, -s * c
        tx, ty = self.tam.x(), self.tam.y()
        return QtGui.QTransform(a, b, cc, d, self.width() / 2 - (a * tx + cc * ty), self.height() / 2 - (b * tx + d * ty))

    # ---- ảnh đệm bản đồ ----
    def _buffer_key(self, L):
        """Ảnh đệm phải vẽ lại khi những thứ này đổi. Tỉ lệ phóng không nằm ở đây: xem _buffer_usable."""
        return (id(L), self.xoay, self.chu_de, self.hien_vet, self.width(), self.height())

    def _buffer_to_screen(self, dem, T):
        """Điểm ảnh đệm → màn hình theo phép chiếu hiện tại (Qt: A * B = áp A rồi B). Cùng tỉ lệ thì chỉ là dời."""
        return dem['Tc'].inverted()[0] * T

    def _buffer_usable(self, dem, L, T):
        """Ảnh đệm còn dùng được? Đang phóng/thu thì dùng tạm (vẽ co giãn) nếu tỉ lệ lệch ≤ 2 lần; phóng xong mà tỉ lệ khác
        lúc vẽ thì vẽ lại cho nét. Lúc nào cũng phải còn phủ kín cửa sổ."""
        if not dem or not L or dem['khoa'] != self._buffer_key(L):
            return False
        ti = self.ty_le / dem['ty_le']
        dang_phong = self.ty_le_dich is not None and self.ty_le != self.ty_le_dich
        if not 0.5 <= ti <= 2.0 or (ti != 1.0 and not dang_phong):
            return False
        W, H = self.width(), self.height()
        o = self._buffer_to_screen(dem, T).inverted()[0].mapRect(QtCore.QRectF(0, 0, W, H))   # cửa sổ trong toạ độ ảnh đệm
        return o.left() >= -0.5 and o.top() >= -0.5 and o.right() <= 2 * W + 0.5 and o.bottom() <= 2 * H + 0.5

    def _paste_buffer(self, g, dem, T, do_dac):
        """Dán ảnh đệm lên màn hình theo phép chiếu hiện tại, độ đục do_dac (dùng khi chuyển mờ)."""
        if do_dac > 0:
            g.setOpacity(do_dac)
            g.setTransform(self._buffer_to_screen(dem, T))
            g.drawPixmap(QtCore.QPointF(0, 0), dem['pix'])
            g.resetTransform()

    def _thinned_trajectory(self):
        """Quỹ đạo để vẽ vào ảnh đệm: nhìn xa thì giữ 1 điểm mỗi ~DIEM_VET điểm ảnh (8.000 điểm khử răng cưa ~40 ms)."""
        buoc, n = max(1, int(DIEM_VET / (self.ty_le * 0.1))), self.vet.size()
        if buoc == 1:
            return self.vet
        if self.vet_thua[0] != (buoc, n):
            diem = [self.vet[i] for i in range(0, n, buoc)]
            diem.append(self.vet.last())
            self.vet_thua = ((buoc, n), QtGui.QPolygonF(diem))
        return self.vet_thua[1]

    def _trajectory_pen(self):
        """Bút vẽ quỹ đạo (màu theo giao diện, nét 3 điểm ảnh, đầu tròn)."""
        mv = QtGui.QColor(self.mau['vet'])
        mv.setAlpha(190)
        but = QtGui.QPen(mv, 3)
        but.setCosmetic(True)
        but.setCapStyle(Qt.RoundCap)
        but.setJoinStyle(Qt.RoundJoin)
        return but

    def _render_buffer(self, L, T):
        """Vẽ bản đồ + lưới 1 m + quỹ đạo vào ảnh đệm gấp đôi cửa sổ, cửa sổ hiện tại nằm giữa."""
        W, H, dpr = self.width(), self.height(), self.devicePixelRatioF()
        pix = QtGui.QPixmap(int(2 * W * dpr), int(2 * H * dpr))
        pix.setDevicePixelRatio(dpr)
        pix.fill(Qt.transparent)
        Tc = T * QtGui.QTransform.fromTranslate(W / 2, H / 2)
        g = QtGui.QPainter(pix)
        # bản đồ: bản thu nhỏ lớn nhất mà 1 điểm ảnh của nó vẫn ≤ ~1 điểm màn hình
        g.setTransform(Tc)
        g.translate(L['ox'], L['oy'])
        g.rotate(math.degrees(L['oyaw']))
        px_o = self.ty_le * L['res']                     # điểm ảnh màn hình / 1 ô
        k, anh = L['muc'][0]
        for kk, aa in L['muc']:
            if px_o * kk <= 1.0:
                k, anh = kk, aa
        g.setRenderHint(QtGui.QPainter.SmoothPixmapTransform, px_o * k < 1.0)
        g.drawImage(QtCore.QRectF(0, 0, anh.width() * k * L['res'], anh.height() * k * L['res']), anh)
        g.setTransform(Tc)
        # lưới 1 m (chỉ phần nằm trong ảnh đệm)
        if self.ty_le > 8:
            but = QtGui.QPen(QtGui.QColor(*self.mau['luoi']))
            but.setCosmetic(True)
            g.setPen(but)
            r = L['res']
            nhin = Tc.inverted()[0].mapRect(QtCore.QRectF(0, 0, 2 * W, 2 * H))
            x0, x1 = max(math.floor(L['ox']), math.floor(nhin.left())), min(math.ceil(L['ox'] + L['w'] * r), math.ceil(nhin.right()))
            y0, y1 = max(math.floor(L['oy']), math.floor(nhin.top())), min(math.ceil(L['oy'] + L['h'] * r), math.ceil(nhin.bottom()))
            for x in range(x0, x1 + 1):
                g.drawLine(QtCore.QLineF(x, y0, x, y1))
            for y in range(y0, y1 + 1):
                g.drawLine(QtCore.QLineF(x0, y, x1, y))
        # quỹ đạo đã đi tới giờ
        if self.hien_vet and self.vet.size() > 1:
            g.setRenderHint(QtGui.QPainter.Antialiasing)
            g.setPen(self._trajectory_pen())
            g.drawPolyline(self._thinned_trajectory())
        g.end()
        self.vet_duoi = QtGui.QPolygonF([self.vet.last()]) if not self.vet.isEmpty() else QtGui.QPolygonF()
        return dict(pix=pix, Tc=Tc, ty_le=self.ty_le, khoa=self._buffer_key(L))

    # ---- vẽ ----
    def paintEvent(self, _):
        """Vẽ 1 khung: dời tâm/tỉ lệ êm, bản đồ từ ảnh đệm (chuyển mờ khi có /map mới), đuôi quỹ đạo, mũi tên robot, số liệu."""
        bay_gio = time.monotonic()
        p = None if self.lech is None else self.pose_at(bay_gio - self.lech - TRE)
        if self.theo and p:                              # camera di chuyển êm
            self.tam_dich = QtCore.QPointF(p['x'], p['y'])
            if self.ty_le_dich is None:
                self.ty_le_dich = 28.0
        if self.tam_dich is not None:
            self.tam += (self.tam_dich - self.tam) * 0.08
        if self.ty_le_dich:
            self.ty_le += (self.ty_le_dich - self.ty_le) * 0.08
            if abs(self.ty_le_dich - self.ty_le) < 1e-3 * self.ty_le_dich:
                self.ty_le = self.ty_le_dich             # đã tới nơi → tỉ lệ đứng yên (ảnh đệm khỏi vẽ lại)

        m = self.mau
        T = self.world_to_screen()
        # quỹ đạo: thêm điểm mỗi 10 cm (vào cả đường đầy đủ lẫn phần đuôi sau ảnh đệm)
        if p and (self.vet.isEmpty() or math.hypot(p['x'] - self.vet.last().x(), p['y'] - self.vet.last().y()) > 0.1):
            q = QtCore.QPointF(p['x'], p['y'])
            self.vet.append(q)
            self.vet_duoi.append(q)

        # bản đồ + lưới + quỹ đạo: từ ảnh đệm (vẽ lại chỉ khi cần), lớp mới hiện dần trên lớp cũ
        u = min(1.0, (bay_gio - self.luc_doi) / CHUYEN_MO)
        if self.vet_duoi.size() > 300:                    # đuôi quỹ đạo dài (robot đứng giữa cửa sổ lâu) → gộp vào ảnh đệm
            self.dem = None
        if self.lop_moi and not self._buffer_usable(self.dem, self.lop_moi, T):
            self.dem = self._render_buffer(self.lop_moi, T)
        g = QtGui.QPainter(self)
        g.fillRect(self.rect(), QtGui.QColor(m['nen']))
        if u < 1 and self._buffer_usable(self.dem_cu, self.lop_cu, T):
            self._paste_buffer(g, self.dem_cu, T, 1.0)
        if self.dem:
            self._paste_buffer(g, self.dem, T, u * u * (3 - 2 * u))
        g.setOpacity(1.0)
        g.setRenderHint(QtGui.QPainter.Antialiasing)
        g.setTransform(T)
        if self.hien_vet and self.vet_duoi.size() > 1:   # đoạn quỹ đạo đi thêm từ lúc vẽ ảnh đệm (ngắn)
            g.setPen(self._trajectory_pen())
            g.drawPolyline(self.vet_duoi)

        # robot: mũi tên có quầng sáng, kích thước cố định trên màn hình
        if p:
            s = T.map(QtCore.QPointF(p['x'], p['y']))
            g.resetTransform()
            g.translate(s)
            nhip = 1 + 0.15 * math.sin(bay_gio * 1000 / 300)
            mr = QtGui.QColor(m['robot'])
            quang = QtGui.QColor(mr)
            quang.setAlpha(46)
            g.setPen(Qt.NoPen)
            g.setBrush(quang)
            g.drawEllipse(QtCore.QPointF(0, 0), 22 * nhip, 22 * nhip)
            g.rotate(-math.degrees(p['yaw'] + self.xoay))
            mui = QtGui.QPolygonF([QtCore.QPointF(15, 0), QtCore.QPointF(-9, 9),
                                   QtCore.QPointF(-4, 0), QtCore.QPointF(-9, -9)])
            g.setBrush(mr)
            g.setPen(QtGui.QPen(QtGui.QColor('white'), 2))
            g.drawPolygon(mui)

        g.resetTransform()
        self._draw_stats(g, bay_gio)
        g.end()

    def _draw_stats(self, g, bay_gio):
        """Vẽ các ô số liệu (tốc độ, quay, quãng đường, thời gian, cỡ bản đồ, diện tích đã quét) và dòng cảnh báo."""
        m, d, L = self.mau, self.cuoi, self.lop_moi
        dong = []
        if d:
            s = d['t'] - self.t0
            dong += [('Tốc độ', '%.2f m/s' % abs(d['v'])), ('Quay', '%.0f°/s' % abs(math.degrees(d['w']))),
                     ('Quãng đường', '%.1f m' % self.quang), ('Thời gian', '%d:%02d' % (s // 60, s % 60))]
        if L:
            dong += [('Bản đồ', '%.0f×%.0f m' % (L['w'] * L['res'], L['h'] * L['res'])),
                     ('Đã quét', '%.0f m²' % (L['da_biet'] * L['res'] ** 2))]
        canh = []
        if not L:
            canh.append('Đang chờ bản đồ /map …')
        if d is None:
            canh.append('Đang chờ vị trí /odom …')
        elif L and d['frame'] and L['frame'] and d['frame'] != L['frame']:
            canh.append('⚠ /odom ở khung "%s", bản đồ ở khung "%s" (cần lio.odom_tren_ban_do: true)' % (d['frame'], L['frame']))
        elif bay_gio - d['den'] > 2.0:
            canh.append('⚠ Mất tín hiệu /odom %.0f s' % (bay_gio - d['den']))

        f_nho, f_lon = QtGui.QFont(), QtGui.QFont()
        f_nho.setPixelSize(12)
        f_lon.setPixelSize(19)
        f_lon.setBold(True)
        o_rong, o_cao, khe = 128, 54, 8
        x, y = 14, 14
        for i, (nhan, gia_tri) in enumerate(dong):
            ox = x + (i % 3) * (o_rong + khe)
            oy = y + (i // 3) * (o_cao + khe)
            g.setPen(Qt.NoPen)
            g.setBrush(QtGui.QColor(*m['the']))
            g.drawRoundedRect(QtCore.QRectF(ox, oy, o_rong, o_cao), 10, 10)
            g.setPen(QtGui.QColor(m['phu']))
            g.setFont(f_nho)
            g.drawText(QtCore.QRectF(ox + 12, oy + 6, o_rong - 16, 16), Qt.AlignLeft, nhan)
            g.setPen(QtGui.QColor(m['chu']))
            g.setFont(f_lon)
            g.drawText(QtCore.QRectF(ox + 12, oy + 22, o_rong - 16, 26), Qt.AlignLeft, gia_tri)
        if canh:
            f_nho.setPixelSize(15)
            g.setFont(f_nho)
            for j, chu in enumerate(canh):
                rong = g.fontMetrics().horizontalAdvance(chu) + 28
                hop = QtCore.QRectF((self.width() - rong) / 2, self.height() - 60 - j * 44, rong, 36)
                g.setPen(Qt.NoPen)
                g.setBrush(QtGui.QColor(*m['the']))
                g.drawRoundedRect(hop, 10, 10)
                g.setPen(QtGui.QColor(m['chu']))
                g.drawText(hop, Qt.AlignCenter, chu)


def main():
    """Mở node ROS (luồng riêng) + cửa sổ Qt; Ctrl+C hoặc đóng cửa sổ thì thoát."""
    rclpy.init(args=sys.argv)
    nghe = RosListener()
    QtWidgets.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    app = QtWidgets.QApplication([sys.argv[0]])
    man = MapWindow(nghe)
    man.showFullScreen() if nghe.toan_man_hinh else man.show()
    for s in (signal.SIGINT, signal.SIGTERM):          # Ctrl+C / run_pipeline.sh tắt → đóng cửa sổ
        signal.signal(s, lambda *_: app.quit())

    def spin_ros():
        """Luồng phụ: chạy rclpy.spin cho node nghe /map, /odom."""
        try:
            rclpy.spin(nghe)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    threading.Thread(target=spin_ros, daemon=True).start()
    nghe.get_logger().info('Đã mở màn hình bản đồ (nghe /map + /odom). Đóng cửa sổ không ảnh hưởng việc vẽ bản đồ.')
    app.exec_()
    nghe.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
