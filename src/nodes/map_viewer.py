#!/usr/bin/env python3
"""
MÀN HÌNH XEM BẢN ĐỒ TRỰC TIẾP – cửa sổ riêng trên màn hình robot (không RViz, không trình duyệt)
  [tự viết – rclpy + Qt (python_qt_binding / PyQt5) có sẵn trong ROS 2 Jazzy bản desktop, không cài thêm]
  Nghe 2 topic chuẩn ROS 2:
    /map  (nav_msgs/OccupancyGrid, ~1 lần/giây khi vẽ bản đồ)
    /odom (nav_msgs/Odometry, 25 lần/giây (robot_localization), khung map → base_link khi lio.odom_in_map_frame: true)
  và vẽ 30 khung/giây (tham số frame_rate): bản đồ mới hiện dần (chuyển mờ 0,8 s), robot trượt mượt (nội suy,
  trễ 0,25 s), quỹ đạo, lưới 1 m, số liệu (v, ω, quãng đường, thời gian, kích thước bản đồ, diện tích đã quét).
  NHẸ (2026-10-22, robot yếu: bản cũ vẽ lại cả bản đồ + lưới + quỹ đạo 60 lần/giây ≈ 0,8 nhân CPU): bản đồ + lưới +
  quỹ đạo vẽ MỘT LẦN vào ảnh đệm gấp đôi cửa sổ; mỗi khung chỉ dời ảnh đệm rồi vẽ robot + số liệu. Ảnh đệm vẽ lại khi
  có /map mới, đổi xoay / phóng / sáng-tối / bật-tắt quỹ đạo, hoặc khi robot đi gần ra mép ảnh đệm.
  MƯỢT VỚI BẢN ĐỒ LỚN (2026-10-24, newdata2 3201 × 2100 ô, quỹ đạo 8.000 điểm: bấm "Overview" làm ảnh đệm vẽ lại
  102 lần trong 4 s, mỗi lần ~49 ms → giật): đang phóng/thu thì dùng tạm ảnh đệm cũ vẽ co giãn, chỉ vẽ lại khi lệch tỉ lệ
  quá 2 lần, hết phủ cửa sổ hoặc phóng xong; quỹ đạo bớt điểm khi nhìn xa; /map đổi sang ảnh bằng 1 lần tra bảng.
Chạy (cùng ROS_DOMAIN_ID với RTAB-Map):
  python3 src/nodes/map_viewer.py [--ros-args -p rotation_deg:=-18 -p fullscreen:=true -p show_trajectory:=false
                     -p frame_rate:=30 -p map_topic:=/map -p odom_topic:=/odom]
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

RENDER_DELAY = 0.25            # vẽ chậm 0,25 s so với dữ liệu để luôn có 2 điểm mà nội suy
FADE_SECONDS = 0.8             # giây chuyển mờ sang bản đồ mới
# màu theo giao diện: background nền, free ô trống, occupied ô vật cản (ô chưa biết trong suốt → thấy nền),
# robot, trajectory quỹ đạo, text chữ chính, subtext chữ phụ, card nền ô số liệu, grid lưới 1 m
THEMES = {
    'dark': dict(background='#0b1220', free='#1c2840', occupied='#e2e8f0', robot='#f87171', trajectory='#60a5fa',
                 text='#e2e8f0', subtext='#94a3b8', card=(17, 24, 39, 230), grid=(226, 232, 240, 14)),
    'light': dict(background='#e9edf2', free='#ffffff', occupied='#1f2937', robot='#ef4444', trajectory='#2563eb',
                  text='#0f172a', subtext='#64748b', card=(255, 255, 255, 235), grid=(15, 23, 42, 16)),
}


PYRAMID_LIMIT_PX = 1024    # bản đồ to hơn số điểm ảnh này thì làm thêm bản thu nhỏ ×2, ×4… để vẽ khi xem xa
CELL_CODE = np.zeros(256, np.uint8)   # giá trị ô (int8 đọc như uint8) → mã ô: 0..64 trống (1), 65..127 vật cản (2),
CELL_CODE[0:65] = 1                   # 128..255 (tức −1 … −128, chưa biết) → 0
CELL_CODE[65:128] = 2
TRAJECTORY_STEP_PX = 3.0   # quỹ đạo trong ảnh đệm: giữ 1 điểm mỗi ~3 điểm ảnh màn hình (điểm gốc cách nhau 10 cm)


def _codes_to_qimage(codes, colors):
    """Mảng mã ô (0 chưa biết, 1 trống, 2 vật cản) → QImage ARGB32 (bản sao riêng)."""
    palette = np.array([0, QtGui.QColor(colors['free']).rgba(), QtGui.QColor(colors['occupied']).rgba()], np.uint32)
    px = np.ascontiguousarray(palette[codes])
    h, w = codes.shape
    return QtGui.QImage(px.data, w, h, 4 * w, QtGui.QImage.Format_ARGB32_Premultiplied).copy()


def make_map_layers(m, colors, theme=''):
    """OccupancyGrid → các QImage (mỗi ô = 1 điểm ảnh, kèm bản thu nhỏ). Hàng 0 của dữ liệu = đáy bản đồ (y nhỏ nhất).
    Dùng numpy (bản đồ 100 × 100 m = 4 triệu ô đổi trong vài chục ms); gọi ở luồng ROS để cửa sổ không bị khựng."""
    w, h = m.info.width, m.info.height
    codes = CELL_CODE[np.frombuffer(m.data, dtype=np.uint8).reshape(h, w)]   # -1 chưa biết, 0..100 xác suất → mã ô
    known_cells = int(np.count_nonzero(codes))                              # số ô đã quét
    levels = [(1, codes)]                                                    # (hệ số thu nhỏ, mảng mã ô)
    while max(levels[-1][1].shape) > PYRAMID_LIMIT_PX:        # thu nhỏ 2×2 → 1, ưu tiên vật cản > trống > chưa biết
        k, a = levels[-1]
        a = np.pad(a, ((0, a.shape[0] % 2), (0, a.shape[1] % 2)))   # cạnh lẻ → thêm 1 hàng/cột "chưa biết"
        levels.append((k * 2, np.maximum(np.maximum(a[0::2, 0::2], a[0::2, 1::2]),   # 4 lát xen kẽ: nhanh ~10× reshape
                                         np.maximum(a[1::2, 0::2], a[1::2, 1::2]))))
    q = m.info.origin.orientation
    return dict(levels=[(k, _codes_to_qimage(a, colors)) for k, a in levels], level_codes=levels, theme=theme,
                ox=m.info.origin.position.x, oy=m.info.origin.position.y,
                oyaw=2 * math.atan2(q.z, q.w), w=w, h=h, res=m.info.resolution,
                known_cells=known_cells, frame=m.header.frame_id)


class RosListener(Node):
    """Node ROS 2: nhận /map và /odom, cất vào chỗ chung cho cửa sổ đọc."""

    def __init__(self):
        """Đọc tham số cửa sổ, đăng ký /map (RELIABLE + TRANSIENT_LOCAL) và /odom."""
        super().__init__('map_viewer')
        dynamic = ParameterDescriptor(dynamic_typing=True)          # rotation_deg:=-18 (số nguyên) hay -18.5 đều nhận
        p = lambda k, v: self.declare_parameter(k, v, dynamic).value
        self.rotation_deg = float(p('rotation_deg', 0.0))
        self.fullscreen = bool(p('fullscreen', False))
        self.show_trajectory = bool(p('show_trajectory', True))    # mở cửa sổ với quỹ đạo bật hay tắt
        self.frame_rate = max(5.0, float(p('frame_rate', 30.0)))   # khung/giây (cũ 60; 30 đủ mượt, nhẹ gấp đôi)
        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p('map_topic', '/map'), self.cb_map, latched_qos)
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.cb_odom, 50)
        self.lock = threading.Lock()
        self.new_map = None          # bản đồ đã đổi sang ảnh, chưa đưa vào cửa sổ
        self.new_odom = []           # các vị trí chưa đưa vào cửa sổ
        self.theme = 'dark'          # cửa sổ đặt lại khi đổi Sáng/Tối

    def cb_map(self, m):
        """Nhận /map: đổi sang ảnh ngay ở luồng ROS, cửa sổ lấy ở khung hình kế tiếp."""
        theme = self.theme
        layers = make_map_layers(m, THEMES[theme], theme)           # làm ở luồng ROS, cửa sổ chỉ việc lấy ảnh
        with self.lock:
            self.new_map = layers

    def cb_odom(self, m):
        """Nhận /odom: lấy x, y, góc, v, ω + giờ nhận, xếp hàng cho cửa sổ."""
        q = m.pose.pose.orientation
        d = dict(t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, frame=m.header.frame_id,
                 x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                 yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                 v=m.twist.twist.linear.x, w=m.twist.twist.angular.z, recv=time.monotonic())
        with self.lock:
            self.new_odom.append(d)


class MapWindow(QtWidgets.QWidget):
    """Cửa sổ Qt: vẽ bản đồ + robot + quỹ đạo + số liệu; nút bấm, phím tắt, chuột."""
    def __init__(self, listener):
        """Khởi tạo trạng thái vẽ (tỉ lệ, tâm nhìn, quỹ đạo, ảnh đệm), nút bấm và bộ hẹn giờ khung hình."""
        super().__init__()
        self.listener = listener
        self.setWindowTitle('Robot map – live view')
        self.resize(1280, 800)
        self.setMouseTracking(False)
        self.theme = 'dark'
        self.colors = THEMES[self.theme]
        self.old_layers = self.layers = None
        self.changed_at = 0.0
        self.odom = []               # bộ đệm vị trí để nội suy
        self.clock_offset = None     # đồng hồ máy − đồng hồ dữ liệu (lọc mượt)
        self.trail = QtGui.QPolygonF()   # quỹ đạo (mét), giữ sẵn – không dựng lại mỗi khung
        self.distance, self.t0, self.last = 0.0, None, None
        self.map_count = 0
        self.scale, self.target_scale = 28.0, None        # điểm ảnh / mét
        self.center, self.target_center = QtCore.QPointF(0, 0), None
        self.rotation = math.radians(listener.rotation_deg)
        self.follow, self.overview, self.show_trail = True, False, listener.show_trajectory
        self.drag_pos = None
        self.buffer = self.old_buffer = None   # ảnh đệm bản đồ (lớp mới / lớp cũ lúc chuyển mờ)
        self.trail_tail = QtGui.QPolygonF()    # phần quỹ đạo đi thêm SAU khi vẽ ảnh đệm (vẽ mỗi khung, ngắn)
        self.thinned_trail = (None, None)      # (bước, số điểm) → quỹ đạo đã bớt điểm, khỏi dựng lại khi chưa đổi
        self._create_buttons()
        t = QtCore.QTimer(self)
        t.timeout.connect(self._on_tick)
        t.start(int(1000 / listener.frame_rate))

    # ---- nút bấm (góc trên phải) ----
    def _create_buttons(self):
        """Tạo hàng nút góc trên phải: Follow robot (theo robot), Overview (toàn cảnh), xoay, Trajectory (quỹ đạo),
        Light/Dark (sáng/tối), Fullscreen (toàn màn hình)."""
        self.button_bar = QtWidgets.QWidget(self)
        row = QtWidgets.QHBoxLayout(self.button_bar)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        self.buttons = {}
        for key, label, action in [('follow', 'Follow robot', lambda: self.set_view_mode(True, False)),
                                   ('overview', 'Overview', lambda: self.set_view_mode(False, True)),
                                   ('rot_left', '⟲', lambda: self.rotate_view(-5)),
                                   ('rot_right', '⟳', lambda: self.rotate_view(5)),
                                   ('trail', '', self.toggle_trajectory), ('theme', 'Light/Dark', self.toggle_theme),
                                   ('fullscreen', 'Fullscreen', self.toggle_fullscreen)]:
            b = QtWidgets.QPushButton(label, self.button_bar)
            b.setFocusPolicy(Qt.NoFocus)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(action)
            row.addWidget(b)
            self.buttons[key] = b
        self._style_buttons()

    def _style_buttons(self):
        """Tô màu nút theo giao diện sáng/tối, làm nổi nút đang bật."""
        c = self.colors
        r, g, b, a = c['card']
        normal_css = ('QPushButton{background:rgba(%d,%d,%d,%d);color:%s;border:1px solid rgba(128,128,128,60);'
                      'border-radius:8px;padding:7px 12px;font-size:14px;}QPushButton:hover{border-color:%s;}'
                      % (r, g, b, a, c['text'], c['trajectory']))
        active_css = ('QPushButton{background:%s;color:white;border:1px solid transparent;border-radius:8px;'
                      'padding:7px 12px;font-size:14px;}' % c['trajectory'])
        for key, button in self.buttons.items():
            active = (key == 'follow' and self.follow) or (key == 'overview' and self.overview) or \
                     (key == 'trail' and self.show_trail)
            button.setStyleSheet(active_css if active else normal_css)
        self.buttons['trail'].setText('Trajectory: On' if self.show_trail else 'Trajectory: Off')
        self.buttons['trail'].setToolTip('Show/hide the path the robot has driven (key V)')
        self.button_bar.adjustSize()
        self._place_buttons()

    def _place_buttons(self):
        """Đặt hàng nút vào góc trên phải cửa sổ."""
        self.button_bar.move(self.width() - self.button_bar.width() - 14, 14)

    def resizeEvent(self, e):
        """Đổi cỡ cửa sổ: đặt lại nút; đang ở chế độ toàn cảnh thì vừa lại bản đồ."""
        self._place_buttons()
        if self.overview:
            self.fit_whole_map()

    # ---- điều khiển ----
    def set_view_mode(self, follow, overview):
        """Chế độ nhìn: theo robot (follow=True), toàn cảnh (overview=True) hoặc tự do (cả hai False)."""
        self.follow, self.overview = follow, overview
        if follow and self.target_scale is None:
            self.target_scale = 28.0
        if overview:
            self.fit_whole_map()
        self._style_buttons()

    def rotate_view(self, degrees):
        """Xoay bản đồ trên màn hình thêm "degrees" độ."""
        self.rotation += math.radians(degrees)
        if self.overview:
            self.fit_whole_map()

    def toggle_trajectory(self):
        """Bật/tắt vẽ quỹ đạo (phím V)."""
        self.show_trail = not self.show_trail
        self._style_buttons()

    def toggle_theme(self):
        """Đổi giao diện sáng/tối (phím L); tô lại bản đồ đang có theo màu mới."""
        self.theme = 'light' if self.theme == 'dark' else 'dark'
        self.listener.theme = self.theme
        self.colors = THEMES[self.theme]
        if self.layers:                              # tô lại bản đồ theo màu mới (mã ô đã có sẵn)
            layers = dict(self.layers)
            layers['levels'] = [(k, _codes_to_qimage(a, self.colors)) for k, a in layers['level_codes']]
            layers['theme'] = self.theme
            self.layers, self.old_layers = layers, None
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
        self.drag_pos = e.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, e):
        """Nhả chuột: thôi kéo."""
        self.drag_pos = None
        self.unsetCursor()

    def mouseMoveEvent(self, e):
        """Kéo chuột: dời tâm nhìn (chuyển sang chế độ tự do)."""
        if self.drag_pos is None:
            return
        dx, dy = e.pos().x() - self.drag_pos.x(), e.pos().y() - self.drag_pos.y()
        self.drag_pos = e.pos()
        c, n, s = math.cos(self.rotation), math.sin(self.rotation), self.scale
        # phép xoay + lật trục y là phép đối xứng → nghịch đảo của nó là chính nó
        self.center = QtCore.QPointF(self.center.x() - (c * dx - n * dy) / s, self.center.y() - (-n * dx - c * dy) / s)
        self.target_center = QtCore.QPointF(self.center)
        if self.follow or self.overview:
            self.set_view_mode(False, False)

    def wheelEvent(self, e):
        """Cuộn chuột: phóng to / thu nhỏ."""
        delta = e.angleDelta().y()
        self.target_scale = max(1.0, min(400.0, (self.target_scale or self.scale) * math.exp(delta * 0.0015)))
        if self.overview:
            self.set_view_mode(self.follow, False)

    def fit_whole_map(self):
        """Đặt tâm + tỉ lệ đích để cả bản đồ vừa cửa sổ (theo góc xoay hiện tại)."""
        layers = self.layers
        if not layers:
            return
        r = layers['res']
        corners = [(layers['ox'], layers['oy']), (layers['ox'] + layers['w'] * r, layers['oy']),
                   (layers['ox'], layers['oy'] + layers['h'] * r),
                   (layers['ox'] + layers['w'] * r, layers['oy'] + layers['h'] * r)]
        c, n = math.cos(self.rotation), math.sin(self.rotation)
        xs = [c * x - n * y for x, y in corners]
        ys = [n * x + c * y for x, y in corners]
        width_m, height_m = max(xs) - min(xs), max(ys) - min(ys)
        self.target_center = QtCore.QPointF(layers['ox'] + layers['w'] * r / 2, layers['oy'] + layers['h'] * r / 2)
        self.target_scale = 0.9 * min(self.width() / width_m, self.height() / height_m)

    # ---- nhận dữ liệu từ ROS (mỗi khung) ----
    def _on_tick(self):
        """Mỗi khung hình: lấy /map, /odom mới từ luồng ROS, cộng quãng đường, rồi yêu cầu vẽ lại."""
        with self.listener.lock:
            m, self.listener.new_map = self.listener.new_map, None
            new_odom, self.listener.new_odom = self.listener.new_odom, []
        if m is not None:
            if m['theme'] != self.theme:           # vừa đổi Sáng/Tối trong lúc luồng ROS đang tô
                m['levels'] = [(k, _codes_to_qimage(a, self.colors)) for k, a in m['level_codes']]
                m['theme'] = self.theme
            self.old_layers, self.layers = self.layers, m
            self.old_buffer, self.buffer = self.buffer, None      # ảnh đệm cũ dùng cho lúc chuyển mờ
            self.changed_at = time.monotonic()
            self.map_count += 1
            if self.overview:
                self.fit_whole_map()
        for d in new_odom:
            offset = d['recv'] - d['t']
            self.clock_offset = offset if self.clock_offset is None else 0.97 * self.clock_offset + 0.03 * offset
            if self.odom and d['t'] <= self.odom[-1]['t']:
                continue
            if self.odom:
                p = self.odom[-1]
                self.distance += math.hypot(d['x'] - p['x'], d['y'] - p['y'])
            if self.t0 is None:
                self.t0 = d['t']
            self.odom.append(d)
            self.last = d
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
        s, c, n = self.scale, math.cos(self.rotation), math.sin(self.rotation)
        a, b, cc, d = s * c, -s * n, -s * n, -s * c
        tx, ty = self.center.x(), self.center.y()
        return QtGui.QTransform(a, b, cc, d, self.width() / 2 - (a * tx + cc * ty), self.height() / 2 - (b * tx + d * ty))

    # ---- ảnh đệm bản đồ ----
    def _buffer_key(self, layers):
        """Ảnh đệm phải vẽ lại khi những thứ này đổi. Tỉ lệ phóng không nằm ở đây: xem _buffer_usable."""
        return (id(layers), self.rotation, self.theme, self.show_trail, self.width(), self.height())

    def _buffer_to_screen(self, buf, T):
        """Điểm ảnh đệm → màn hình theo phép chiếu hiện tại (Qt: A * B = áp A rồi B). Cùng tỉ lệ thì chỉ là dời."""
        return buf['Tc'].inverted()[0] * T

    def _buffer_usable(self, buf, layers, T):
        """Ảnh đệm còn dùng được? Đang phóng/thu thì dùng tạm (vẽ co giãn) nếu tỉ lệ lệch ≤ 2 lần; phóng xong mà tỉ lệ khác
        lúc vẽ thì vẽ lại cho nét. Lúc nào cũng phải còn phủ kín cửa sổ."""
        if not buf or not layers or buf['key'] != self._buffer_key(layers):
            return False
        ratio = self.scale / buf['scale']
        zooming = self.target_scale is not None and self.scale != self.target_scale
        if not 0.5 <= ratio <= 2.0 or (ratio != 1.0 and not zooming):
            return False
        W, H = self.width(), self.height()
        o = self._buffer_to_screen(buf, T).inverted()[0].mapRect(QtCore.QRectF(0, 0, W, H))   # cửa sổ trong toạ độ ảnh đệm
        return o.left() >= -0.5 and o.top() >= -0.5 and o.right() <= 2 * W + 0.5 and o.bottom() <= 2 * H + 0.5

    def _paste_buffer(self, g, buf, T, opacity):
        """Dán ảnh đệm lên màn hình theo phép chiếu hiện tại, độ đục opacity (dùng khi chuyển mờ)."""
        if opacity > 0:
            g.setOpacity(opacity)
            g.setTransform(self._buffer_to_screen(buf, T))
            g.drawPixmap(QtCore.QPointF(0, 0), buf['pix'])
            g.resetTransform()

    def _thinned_trajectory(self):
        """Quỹ đạo để vẽ vào ảnh đệm: nhìn xa thì giữ 1 điểm mỗi ~TRAJECTORY_STEP_PX điểm ảnh (8.000 điểm khử răng cưa
        ~40 ms)."""
        step, n = max(1, int(TRAJECTORY_STEP_PX / (self.scale * 0.1))), self.trail.size()
        if step == 1:
            return self.trail
        if self.thinned_trail[0] != (step, n):
            points = [self.trail[i] for i in range(0, n, step)]
            points.append(self.trail.last())
            self.thinned_trail = ((step, n), QtGui.QPolygonF(points))
        return self.thinned_trail[1]

    def _trajectory_pen(self):
        """Bút vẽ quỹ đạo (màu theo giao diện, nét 3 điểm ảnh, đầu tròn)."""
        color = QtGui.QColor(self.colors['trajectory'])
        color.setAlpha(190)
        pen = QtGui.QPen(color, 3)
        pen.setCosmetic(True)
        pen.setCapStyle(Qt.RoundCap)
        pen.setJoinStyle(Qt.RoundJoin)
        return pen

    def _render_buffer(self, layers, T):
        """Vẽ bản đồ + lưới 1 m + quỹ đạo vào ảnh đệm gấp đôi cửa sổ, cửa sổ hiện tại nằm giữa."""
        W, H, dpr = self.width(), self.height(), self.devicePixelRatioF()
        pix = QtGui.QPixmap(int(2 * W * dpr), int(2 * H * dpr))
        pix.setDevicePixelRatio(dpr)
        pix.fill(Qt.transparent)
        Tc = T * QtGui.QTransform.fromTranslate(W / 2, H / 2)
        g = QtGui.QPainter(pix)
        # bản đồ: bản thu nhỏ lớn nhất mà 1 điểm ảnh của nó vẫn ≤ ~1 điểm màn hình
        g.setTransform(Tc)
        g.translate(layers['ox'], layers['oy'])
        g.rotate(math.degrees(layers['oyaw']))
        px_per_cell = self.scale * layers['res']           # điểm ảnh màn hình / 1 ô
        factor, img = layers['levels'][0]
        for f, im in layers['levels']:
            if px_per_cell * f <= 1.0:
                factor, img = f, im
        g.setRenderHint(QtGui.QPainter.SmoothPixmapTransform, px_per_cell * factor < 1.0)
        g.drawImage(QtCore.QRectF(0, 0, img.width() * factor * layers['res'], img.height() * factor * layers['res']), img)
        g.setTransform(Tc)
        # lưới 1 m (chỉ phần nằm trong ảnh đệm)
        if self.scale > 8:
            pen = QtGui.QPen(QtGui.QColor(*self.colors['grid']))
            pen.setCosmetic(True)
            g.setPen(pen)
            r = layers['res']
            view = Tc.inverted()[0].mapRect(QtCore.QRectF(0, 0, 2 * W, 2 * H))
            x0 = max(math.floor(layers['ox']), math.floor(view.left()))
            x1 = min(math.ceil(layers['ox'] + layers['w'] * r), math.ceil(view.right()))
            y0 = max(math.floor(layers['oy']), math.floor(view.top()))
            y1 = min(math.ceil(layers['oy'] + layers['h'] * r), math.ceil(view.bottom()))
            for x in range(x0, x1 + 1):
                g.drawLine(QtCore.QLineF(x, y0, x, y1))
            for y in range(y0, y1 + 1):
                g.drawLine(QtCore.QLineF(x0, y, x1, y))
        # quỹ đạo đã đi tới giờ
        if self.show_trail and self.trail.size() > 1:
            g.setRenderHint(QtGui.QPainter.Antialiasing)
            g.setPen(self._trajectory_pen())
            g.drawPolyline(self._thinned_trajectory())
        g.end()
        self.trail_tail = QtGui.QPolygonF([self.trail.last()]) if not self.trail.isEmpty() else QtGui.QPolygonF()
        return dict(pix=pix, Tc=Tc, scale=self.scale, key=self._buffer_key(layers))

    # ---- vẽ ----
    def paintEvent(self, _):
        """Vẽ 1 khung: dời tâm/tỉ lệ êm, bản đồ từ ảnh đệm (chuyển mờ khi có /map mới), đuôi quỹ đạo, mũi tên robot, số liệu."""
        now = time.monotonic()
        p = None if self.clock_offset is None else self.pose_at(now - self.clock_offset - RENDER_DELAY)
        if self.follow and p:                              # camera di chuyển êm
            self.target_center = QtCore.QPointF(p['x'], p['y'])
            if self.target_scale is None:
                self.target_scale = 28.0
        if self.target_center is not None:
            self.center += (self.target_center - self.center) * 0.08
        if self.target_scale:
            self.scale += (self.target_scale - self.scale) * 0.08
            if abs(self.target_scale - self.scale) < 1e-3 * self.target_scale:
                self.scale = self.target_scale             # đã tới nơi → tỉ lệ đứng yên (ảnh đệm khỏi vẽ lại)

        c = self.colors
        T = self.world_to_screen()
        # quỹ đạo: thêm điểm mỗi 10 cm (vào cả đường đầy đủ lẫn phần đuôi sau ảnh đệm)
        if p and (self.trail.isEmpty() or math.hypot(p['x'] - self.trail.last().x(), p['y'] - self.trail.last().y()) > 0.1):
            q = QtCore.QPointF(p['x'], p['y'])
            self.trail.append(q)
            self.trail_tail.append(q)

        # bản đồ + lưới + quỹ đạo: từ ảnh đệm (vẽ lại chỉ khi cần), lớp mới hiện dần trên lớp cũ
        u = min(1.0, (now - self.changed_at) / FADE_SECONDS)
        if self.trail_tail.size() > 300:            # đuôi quỹ đạo dài (robot đứng giữa cửa sổ lâu) → gộp vào ảnh đệm
            self.buffer = None
        if self.layers and not self._buffer_usable(self.buffer, self.layers, T):
            self.buffer = self._render_buffer(self.layers, T)
        g = QtGui.QPainter(self)
        g.fillRect(self.rect(), QtGui.QColor(c['background']))
        if u < 1 and self._buffer_usable(self.old_buffer, self.old_layers, T):
            self._paste_buffer(g, self.old_buffer, T, 1.0)
        if self.buffer:
            self._paste_buffer(g, self.buffer, T, u * u * (3 - 2 * u))
        g.setOpacity(1.0)
        g.setRenderHint(QtGui.QPainter.Antialiasing)
        g.setTransform(T)
        if self.show_trail and self.trail_tail.size() > 1:   # đoạn quỹ đạo đi thêm từ lúc vẽ ảnh đệm (ngắn)
            g.setPen(self._trajectory_pen())
            g.drawPolyline(self.trail_tail)

        # robot: mũi tên có quầng sáng, kích thước cố định trên màn hình
        if p:
            s = T.map(QtCore.QPointF(p['x'], p['y']))
            g.resetTransform()
            g.translate(s)
            pulse = 1 + 0.15 * math.sin(now * 1000 / 300)
            robot_color = QtGui.QColor(c['robot'])
            halo = QtGui.QColor(robot_color)
            halo.setAlpha(46)
            g.setPen(Qt.NoPen)
            g.setBrush(halo)
            g.drawEllipse(QtCore.QPointF(0, 0), 22 * pulse, 22 * pulse)
            g.rotate(-math.degrees(p['yaw'] + self.rotation))
            arrow = QtGui.QPolygonF([QtCore.QPointF(15, 0), QtCore.QPointF(-9, 9),
                                     QtCore.QPointF(-4, 0), QtCore.QPointF(-9, -9)])
            g.setBrush(robot_color)
            g.setPen(QtGui.QPen(QtGui.QColor('white'), 2))
            g.drawPolygon(arrow)

        g.resetTransform()
        self._draw_stats(g, now)
        g.end()

    def _draw_stats(self, g, now):
        """Vẽ các ô số liệu (tốc độ, quay, quãng đường, thời gian, cỡ bản đồ, diện tích đã quét) và dòng cảnh báo."""
        c, d, layers = self.colors, self.last, self.layers
        tiles = []
        if d:
            s = d['t'] - self.t0
            tiles += [('Speed', '%.2f m/s' % abs(d['v'])), ('Turn rate', '%.0f°/s' % abs(math.degrees(d['w']))),
                      ('Distance', '%.1f m' % self.distance), ('Time', '%d:%02d' % (s // 60, s % 60))]
        if layers:
            tiles += [('Map size', '%.0f×%.0f m' % (layers['w'] * layers['res'], layers['h'] * layers['res'])),
                      ('Scanned', '%.0f m²' % (layers['known_cells'] * layers['res'] ** 2))]
        warnings = []
        if not layers:
            warnings.append('Waiting for map /map …')
        if d is None:
            warnings.append('Waiting for position /odom …')
        elif layers and d['frame'] and layers['frame'] and d['frame'] != layers['frame']:
            warnings.append('⚠ /odom is in frame "%s", the map in frame "%s" (set lio.odom_in_map_frame: true)'
                            % (d['frame'], layers['frame']))
        elif now - d['recv'] > 2.0:
            warnings.append('⚠ No /odom signal for %.0f s' % (now - d['recv']))

        font_small, font_big = QtGui.QFont(), QtGui.QFont()
        font_small.setPixelSize(12)
        font_big.setPixelSize(19)
        font_big.setBold(True)
        tile_w, tile_h, gap = 128, 54, 8
        x, y = 14, 14
        for i, (label, value) in enumerate(tiles):
            ox = x + (i % 3) * (tile_w + gap)
            oy = y + (i // 3) * (tile_h + gap)
            g.setPen(Qt.NoPen)
            g.setBrush(QtGui.QColor(*c['card']))
            g.drawRoundedRect(QtCore.QRectF(ox, oy, tile_w, tile_h), 10, 10)
            g.setPen(QtGui.QColor(c['subtext']))
            g.setFont(font_small)
            g.drawText(QtCore.QRectF(ox + 12, oy + 6, tile_w - 16, 16), Qt.AlignLeft, label)
            g.setPen(QtGui.QColor(c['text']))
            g.setFont(font_big)
            g.drawText(QtCore.QRectF(ox + 12, oy + 22, tile_w - 16, 26), Qt.AlignLeft, value)
        if warnings:
            font_small.setPixelSize(15)
            g.setFont(font_small)
            for j, text in enumerate(warnings):
                width = g.fontMetrics().horizontalAdvance(text) + 28
                box = QtCore.QRectF((self.width() - width) / 2, self.height() - 60 - j * 44, width, 36)
                g.setPen(Qt.NoPen)
                g.setBrush(QtGui.QColor(*c['card']))
                g.drawRoundedRect(box, 10, 10)
                g.setPen(QtGui.QColor(c['text']))
                g.drawText(box, Qt.AlignCenter, text)


def main():
    """Mở node ROS (luồng riêng) + cửa sổ Qt; Ctrl+C hoặc đóng cửa sổ thì thoát."""
    rclpy.init(args=sys.argv)
    listener = RosListener()
    QtWidgets.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    app = QtWidgets.QApplication([sys.argv[0]])
    window = MapWindow(listener)
    window.showFullScreen() if listener.fullscreen else window.show()
    for s in (signal.SIGINT, signal.SIGTERM):          # Ctrl+C / run_pipeline.sh tắt → đóng cửa sổ
        signal.signal(s, lambda *_: app.quit())

    def spin_ros():
        """Luồng phụ: chạy rclpy.spin cho node nghe /map, /odom."""
        try:
            rclpy.spin(listener)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    threading.Thread(target=spin_ros, daemon=True).start()
    listener.get_logger().info('Map window opened (listening to /map + /odom). '
                               'Closing the window does not affect mapping.')
    app.exec_()
    listener.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
