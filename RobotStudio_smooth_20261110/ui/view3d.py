import numpy as np
import pyvista as pv
from pyvistaqt import QtInteractor
from PyQt5.QtWidgets import QWidget, QHBoxLayout, QPushButton
from PyQt5.QtCore import QTimer
from core.theme import set_role
from core.view_style import view_style
from core.i18n import tr, language_manager
from kinematics.robot_model import load_robot_config, load_link_render_mesh, preload_link_meshes

# ==========================================
# KHUNG 3D DÙNG CHUNG CHO CÁC TRANG (Home, Move, Program): dựng cảnh, vẽ robot, nút camera
# ==========================================

# Windows: Qt chạy chu kỳ lặp ≥ 20 ms bằng timer thường (độ phân giải ~15,6 ms) nên 20 ms thành ~31 ms;
# chu kỳ < 20 ms dùng timer đa phương tiện, chính xác. Bước của thao tác nhấn giữ tính theo thời gian thực
# (HoldRamp) nên chu kỳ lệch 1 ms không đổi tốc độ, chỉ làm chuyển động mượt hơn
PRECISE_REPEAT_MS = 19

def enable_hold_repeat(btn, interval_ms, delay_ms=0):
    """Nhấn giữ nút -> phát tín hiệu clicked lặp lại mỗi interval_ms"""
    btn.setAutoRepeat(True)
    btn.setAutoRepeatDelay(delay_ms)
    btn.setAutoRepeatInterval(min(interval_ms, PRECISE_REPEAT_MS) if interval_ms <= 20 else interval_ms)

COLLISION_COLOR = "#FF1744"     # Khâu đang va chạm (khi robot bị khóa)
CALIB_COLOR = "#00C853"         # Khâu đang hiệu chỉnh mốc 0 (trang Move)
# Màu từng khâu và nền khung 3D do người dùng chọn ở trang Setting: core/view_style.py
# Đổ bóng mượt, cạnh sắc giữ nét: lưới đã tính sẵn pháp tuyến (tách đỉnh ở cạnh sắc) 1 lần cho cả 3 khung 3D
# (load_link_render_mesh) -> add_mesh dùng thẳng pháp tuyến đó, không tính lại cho từng khung
LINK_MATERIAL = dict(smooth_shading=True, split_sharp_edges=False, pbr=True, metallic=0.2, roughness=0.25)

# Thanh camera gọn ở góc khung 3D: (ký hiệu, hành động, khoá ngôn ngữ của chú thích).
# Dịch / xoay tự do bằng chuột ngay trong khung 3D (giữ chuột trái: xoay, chuột giữa hoặc Shift + chuột trái: dịch)
NAV_BUTTONS_INFO = [
    ("−", "zoom_out", "view.tip_zoom_out"), ("+", "zoom_in", "view.tip_zoom_in"),
    ("⭯", "rotate_left", "view.tip_rotate_left"), ("⭮", "rotate_right", "view.tip_rotate_right"),
    ("⛶", "home", "view.tip_reset"),
]
NAV_BUTTON_SIZE = 26

# ==========================================
# PHẦN XỬ LÝ 3D DÙNG CHUNG CHO HOME PAGE VÀ MOVE PAGE
# ==========================================
class Robot3DMixin:
    def init_robot_config(self):
        t, axes, link_names, limits = load_robot_config()
        self.t = dict(t)
        self.axes = dict(axes)
        self.link_names = dict(link_names)
        # Giới hạn khớp đang áp dụng (ray GX do người dùng đặt ở trang Setting); đổi -> gọi apply_limits() của trang
        from kinematics.joint_limits import joint_limits
        self.limits = joint_limits().limits()
        joint_limits().changed.connect(self._on_limits_changed)
        self.joint_values = {i: 0.0 for i in range(2, 9)}
        # Bộ động học dùng chung cho mọi trang (import tại chỗ: tạo khi trang 3D đầu tiên mở)
        from kinematics.control_robot import get_kinematics
        self.kinematics = get_kinematics()
        self._render_pending = False
        # Va chạm -> tô đỏ các khâu liên quan trên khung 3D (mọi trang)
        from kinematics.collision import collision_guard
        collision_guard().lock_changed.connect(self._on_collision_lock)

    def _on_collision_lock(self, locked):
        from kinematics.collision import collision_guard
        if not hasattr(self, "actors"):
            return
        self._collision_links = {k for a, b, _ in collision_guard().hits for k in (a, b)} if locked else set()
        self.refresh_link_colors()

    def link_display_color(self, i):
        """Màu đang vẽ của khâu i: va chạm (đỏ) > đang hiệu chỉnh mốc 0 (xanh lá) > màu người dùng chọn"""
        if i in getattr(self, "_collision_links", ()):
            return COLLISION_COLOR
        if i in (getattr(self, "calib_keys", None) or ()):
            return CALIB_COLOR
        return view_style().link_color(i)

    def refresh_link_colors(self):
        for i, actor in getattr(self, "actors", {}).items():
            actor.prop.color = self.link_display_color(i)
        self.request_render()

    def _on_limits_changed(self):
        from kinematics.joint_limits import joint_limits
        self.limits = joint_limits().limits()
        if hasattr(self, "apply_limits"):
            self.apply_limits()

    def create_plotter(self, parent):
        # auto_update=False: tắt timer tự render 5 lần/giây của pyvistaqt,
        # chỉ render khi thực sự có thay đổi.
        # Khử răng cưa bằng FXAA (lọc 1 lần trên ảnh) thay cho MSAA 8x mặc định: trên card đồ họa tích hợp
        # (Intel UHD 630) MSAA 8x làm mỗi khung hình chậm ~2 lần (17 -> 8 ms vẽ, 23 -> 42 hình/giây), hình gần như nhau
        plotter = QtInteractor(parent, auto_update=False, multi_samples=0)
        plotter.enable_anti_aliasing("fxaa")
        return plotter

    def request_render(self):
        """Gộp nhiều yêu cầu render liên tiếp (kéo slider, giữ nút) thành 1 lần vẽ"""
        if not self._render_pending:
            self._render_pending = True
            QTimer.singleShot(0, self._do_render)

    def _do_render(self):
        self._render_pending = False
        self.plotter.reset_camera_clipping_range()
        # Chỉ yêu cầu Qt vẽ lại khung 3D: paintGL của pyvistaqt luôn tự render cảnh. plotter.render() sẽ render
        # thêm 1 lần nữa trước đó (mỗi khung hình vẽ 2 lần). Khung 3D đang ẩn thì vẽ khi hiện lại
        self.plotter.update()

    def setup_studio(self):
        self._apply_background()
        self.plotter.add_light(pv.Light(position=(600, 600, 1200), intensity=1.0))
        self.plotter.add_light(pv.Light(position=(-600, -600, 800), intensity=0.6))
        self._add_axes()
        # Đổi màu khâu / nền ở trang Setting -> áp dụng ngay
        view_style().changed.connect(self._on_view_style_changed)
        # Hiển thị trục xoay định hướng ở góc trên cùng
        try: self.plotter.add_camera_orientation_widget()
        except Exception: pass

    def add_link_actors(self):
        self.actors = {}
        names = {i: self.link_names.get(i, f"Link{i}") for i in range(1, 9)}
        angle = self.plotter.theme.sharp_edges_feature_angle     # Góc cạnh sắc như add_mesh(split_sharp_edges=True)
        preload_link_meshes(names.values(), angle)               # Khung 3D đầu tiên: 8 khâu tính song song
        for i, name in names.items():
            mesh = load_link_render_mesh(name, angle)
            if mesh is not None:
                self.actors[i] = self.plotter.add_mesh(mesh, color=self.link_display_color(i), **LINK_MATERIAL)
        if 1 in self.actors: self.actors[1].user_matrix = np.eye(4)

    def _apply_background(self):
        bottom, top = view_style().background()
        self.plotter.set_background(bottom, top=top)

    def _add_axes(self):
        """Trục X/Y/Z ở góc khung 3D theo màu chữ của theme. Màu không đổi thì giữ trục đang có: dựng lại trục phải
        xoá trục cũ, việc này bắt khung 3D vẽ lại cả cảnh (~0,5 s lần đầu)"""
        color = view_style().axes_text()
        if color != getattr(self, "_axes_color", None):
            self.plotter.add_axes(color=color)
            self._axes_color = color

    def apply_view_theme(self):
        """Đổi theme: chỉ đổi màu nền khung 3D (khi nền theo giao diện) và màu chữ trục X/Y/Z,
        không đụng tới mô hình / mô phỏng"""
        try:
            self._apply_background()
            self._add_axes()
            self.request_render()
        except Exception:
            pass    # Khung 3D đã đóng (lúc thoát phần mềm)

    def _on_view_style_changed(self):
        """Người dùng đổi màu khâu / nền khung 3D ở trang Setting"""
        self.apply_view_theme()
        try:
            self.refresh_link_colors()
        except Exception:
            pass

    def compute_link_matrices(self):
        """Động học thuận: trả về {khâu 2..8: ma trận 4x4} (dùng FK tối ưu 3x3 của control_robot)"""
        return self.kinematics.link_matrices(self.joint_values)

    def reset_view(self):
        self.plotter.renderer.reset_camera(render=False)
        self.request_render()

    # =========================================================
    # NÚT ĐIỀU HƯỚNG CAMERA (màu theo theme, style "navPanel" trong assets/themes/style.qss)
    # =========================================================
    def create_navigation_panel(self):
        nav_panel = set_role(QWidget(), "navPanel")
        row = QHBoxLayout(nav_panel)
        row.setSpacing(2); row.setContentsMargins(3, 3, 3, 3)
        buttons = []
        for char, action, tip in NAV_BUTTONS_INFO:
            btn = QPushButton(char)
            btn.setFixedSize(NAV_BUTTON_SIZE, NAV_BUTTON_SIZE)
            if action in ("zoom_in", "zoom_out"):
                enable_hold_repeat(btn, 40, delay_ms=200)
            btn.clicked.connect(lambda _, act=action: self.control_3d_camera(act))
            row.addWidget(btn)
            buttons.append((btn, tip))

        def retranslate(*_):
            for btn, tip in buttons:
                btn.setToolTip(tr(tip))
        retranslate()
        language_manager().language_changed.connect(retranslate)
        nav_panel.setFixedSize(nav_panel.sizeHint())
        return nav_panel

    def control_3d_camera(self, action):
        try:
            cam = self.plotter.camera
            step_pan, step_angle = 40.0, 45.0
            if action == "zoom_in": cam.Zoom(1.05)
            elif action == "zoom_out": cam.Zoom(0.95)
            elif action == "rotate_left": cam.Azimuth(step_angle)
            elif action == "rotate_right": cam.Azimuth(-step_angle)
            elif action == "home": self.plotter.renderer.reset_camera(render=False)
            elif action in ["left", "right", "up", "down"]:
                pos, focal, up = self.plotter.camera_position
                pos, focal, up = np.array(pos), np.array(focal), np.array(up)
                vec_dir = focal - pos
                norm_dir = np.linalg.norm(vec_dir)
                if norm_dir == 0: return
                vec_dir = vec_dir / norm_dir
                vec_right = np.cross(vec_dir, up)
                norm_right = np.linalg.norm(vec_right)
                if norm_right == 0: return
                vec_right = vec_right / norm_right
                vec_up_ortho = np.cross(vec_right, vec_dir)

                if action == "left": shift = vec_right * step_pan
                elif action == "right": shift = -vec_right * step_pan
                elif action == "up": shift = -vec_up_ortho * step_pan
                else: shift = vec_up_ortho * step_pan

                self.plotter.camera_position = [tuple(pos + shift), tuple(focal + shift), tuple(up)]
            self.request_render()
        except Exception: pass
