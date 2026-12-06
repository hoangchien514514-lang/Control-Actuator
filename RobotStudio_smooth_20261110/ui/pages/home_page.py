import time
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
                             QFrame, QLabel, QProgressBar)
from PyQt5.QtCore import Qt, QTimer
from ui.view3d import Robot3DMixin
from ui.widgets.log_panel import LogPanel
from ui.widgets.splitter import ResizableSplitter
from core.i18n import tr, language_manager, joint_name
from core.theme import theme_manager, set_role, set_state
from core.user_settings import load_run_stats, save_run_seconds

# ==========================================
# TRANG HOME: TỔNG QUAN
#   - Hàng thẻ số liệu: trạng thái chương trình, tốc độ, vị trí TCP,
#     thời gian hoạt động (cộng dồn qua mọi lần mở phần mềm kể từ lần sử dụng đầu tiên)
#   - Mô hình robot 3D (đồng bộ tư thế từ trang Move / Program)
#   - Giá trị các khớp (thanh thể hiện vị trí trong giới hạn khớp) và nhật ký hoạt động
#   Dữ liệu do cửa sổ chính đẩy vào: sync_3d_state, set_speed, set_program_state, set_program_info
# ==========================================

JOINT_BAR_STEPS = 1000      # Độ phân giải thanh vị trí khớp
UPTIME_SAVE_MS = 30000      # Lưu thời gian hoạt động định kỳ (không mất số liệu nếu phần mềm bị tắt đột ngột)
STATE_KEYS = {"idle": ("home.state_idle", "info"), "running": ("home.state_running", "ok"),
              "paused": ("home.state_paused", "warn")}     # trạng thái -> (khoá ngôn ngữ, màu)

class HomePage(Robot3DMixin, QWidget):
    def __init__(self):
        super().__init__()
        # Nền trang theo theme (style "page" trong assets/themes/style.qss)
        set_role(self, "page")
        self.setAttribute(Qt.WA_StyledBackground, True)

        self.init_robot_config()
        self.card_titles = []           # (nhãn, khoá ngôn ngữ) tiêu đề thẻ
        self.program_state = "idle"
        self.program_counts = (0, 0)    # (số điểm, số lệnh)
        self.speed = (100, 0.0, 0.0)    # (%, khớp quay °/s, ray / TCP mm/s tối đa)
        # Thời gian hoạt động = tổng các lần mở trước (đã lưu) + thời gian của lần mở này
        self.first_use, self.run_seconds_before = load_run_stats()
        self.started_at = time.monotonic()

        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setSpacing(10)

        # 1. HÀNG THẺ SỐ LIỆU
        tiles = QHBoxLayout()
        tiles.setSpacing(10)
        self.tile_state = self._make_tile("home.card_status")
        self.tile_speed = self._make_tile("home.card_speed")
        self.tile_tcp = self._make_tile("home.card_tcp")
        self.tile_uptime = self._make_tile("home.card_uptime")
        for tile in (self.tile_state, self.tile_speed, self.tile_tcp, self.tile_uptime):
            tiles.addWidget(tile["card"])
        main_layout.addLayout(tiles)

        # 2. ROBOT 3D (trái) | CÁC KHỚP + NHẬT KÝ (phải) – kéo đường phân cách để đổi kích thước
        body = ResizableSplitter(Qt.Horizontal, "home")
        main_layout.addWidget(body, stretch=1)

        card_robot, lay_robot = self._make_card("home.robot")
        frame_3d = set_role(QFrame(), "view3d")
        self.layout_3d = QGridLayout(frame_3d)
        self.layout_3d.setContentsMargins(0, 0, 0, 0)
        self.plotter = self.create_plotter(frame_3d)
        self.layout_3d.addWidget(self.plotter.interactor, 0, 0)
        lay_robot.addWidget(frame_3d, stretch=1)
        card_robot.setMinimumWidth(280)
        body.add(card_robot, stretch=5, ratio=5)

        right = ResizableSplitter(Qt.Vertical, "home_right")
        body.add(right, stretch=6, ratio=6)

        card_joints, lay_joints = self._make_card("home.card_joints")
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(7)
        self.joint_rows = {}            # {khớp: (nhãn, thanh vị trí, nhãn giá trị)}
        for row, i in enumerate(range(2, 9)):
            lbl = set_role(QLabel(), "jointLabel")
            bar = set_role(QProgressBar(), "jointBar")
            bar.setRange(0, JOINT_BAR_STEPS)
            bar.setTextVisible(False)
            bar.setFixedHeight(6)
            val = set_role(QLabel(), "jointValue")
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setMinimumWidth(90)
            grid.addWidget(lbl, row, 0)
            grid.addWidget(bar, row, 1)
            grid.addWidget(val, row, 2)
            self.joint_rows[i] = (lbl, bar, val)
        grid.setColumnStretch(1, 1)
        lay_joints.addLayout(grid)
        right.add(card_joints)

        card_log, lay_log = self._make_card("home.card_log")
        self.log_panel = LogPanel()
        lay_log.addWidget(self.log_panel, stretch=1)
        right.add(card_log, stretch=1, ratio=1)

        # Khởi tạo mô hình và các cụm nút điều khiển 3D
        self.setup_studio()
        self.load_models()
        self.setup_navigation_buttons()

        # Thời gian hoạt động: cập nhật mỗi giây
        self._uptime_timer = QTimer(self)
        self._uptime_timer.timeout.connect(self.update_uptime)
        self._uptime_timer.start(1000)
        self._uptime_save_timer = QTimer(self)
        self._uptime_save_timer.timeout.connect(self.save_uptime)
        self._uptime_save_timer.start(UPTIME_SAVE_MS)

        # Đổi ngôn ngữ / theme -> cập nhật ngay
        language_manager().language_changed.connect(self.retranslate_ui)
        theme_manager().theme_changed.connect(self.apply_theme)
        self.retranslate_ui()

    # =========================================================
    # DỰNG GIAO DIỆN
    # =========================================================
    def _make_card(self, title_key):
        card = set_role(QFrame(), "card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(14, 10, 14, 12)
        lay.setSpacing(8)
        title = set_role(QLabel(), "cardTitle")
        self.card_titles.append((title, title_key))
        lay.addWidget(title)
        return card, lay

    def _make_tile(self, title_key):
        """Thẻ số liệu: tiêu đề nhỏ, giá trị lớn, dòng phụ"""
        card = set_role(QFrame(), "card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(16, 12, 16, 12)
        lay.setSpacing(2)
        caption = set_role(QLabel(), "tileCaption")
        value = set_role(QLabel(), "tileValue")
        sub = set_role(QLabel(), "tileSub")
        for w in (caption, value, sub):
            lay.addWidget(w)
        self.card_titles.append((caption, title_key))
        return {"card": card, "value": value, "sub": sub}

    def retranslate_ui(self, *_):
        """Đặt lại toàn bộ chữ theo ngôn ngữ đang chọn"""
        for lbl, key in self.card_titles:
            lbl.setText(tr(key))
        for i, (lbl, _, _) in self.joint_rows.items():
            lbl.setText(joint_name(i))
        self.refresh_tiles()
        self.refresh_joints()

    def apply_theme(self):
        """Phần màu không nằm trong stylesheet: nền khung 3D"""
        self.apply_view_theme()

    # =========================================================
    # DỮ LIỆU TỪ CỬA SỔ CHÍNH
    # =========================================================
    def set_speed(self, pct, joint_speed, linear_speed):
        """% tốc độ và tốc độ tối đa của điều khiển tay: khớp quay (°/s), ray / TCP (mm/s)"""
        self.speed = (pct, joint_speed, linear_speed)
        self.refresh_tiles()

    def set_program_state(self, state):
        self.program_state = state
        self.refresh_tiles()

    def set_program_info(self, n_points, n_commands):
        self.program_counts = (n_points, n_commands)
        self.refresh_tiles()

    def refresh_tiles(self):
        key, state = STATE_KEYS.get(self.program_state, STATE_KEYS["idle"])
        self.tile_state["value"].setText(tr(key))
        set_state(self.tile_state["value"], state)
        self.tile_state["sub"].setText(tr("home.program_info", np=self.program_counts[0], nc=self.program_counts[1]))

        pct, joint_speed, linear_speed = self.speed
        self.tile_speed["value"].setText(f"{pct}%")
        self.tile_speed["sub"].setText(tr("home.speed_detail", deg=joint_speed, mm=linear_speed))

        x, y, z = self.kinematics.tcp_pose(self.joint_values)[:3, 3]
        self.tile_tcp["value"].setText(f"{x:.1f}   {y:.1f}   {z:.1f}")
        self.tile_tcp["sub"].setText(tr("home.tcp_detail"))

        self.tile_uptime["sub"].setText(tr("home.uptime_since", t=self.first_use.toString("dd/MM/yyyy")))
        self.update_uptime()

    def total_run_seconds(self):
        return self.run_seconds_before + (time.monotonic() - self.started_at)

    def update_uptime(self):
        s = int(self.total_run_seconds())
        hms = f"{s // 3600 % 24:02d}:{s // 60 % 60:02d}:{s % 60:02d}"
        days = s // 86400
        self.tile_uptime["value"].setText(tr("home.uptime_days", d=days, hms=hms) if days else hms)

    def save_uptime(self):
        save_run_seconds(self.total_run_seconds())

    def apply_limits(self):
        """Giới hạn khớp đổi -> vẽ lại thanh vị trí các khớp"""
        self.refresh_joints()

    def refresh_joints(self):
        for i, (_, bar, val) in self.joint_rows.items():
            lo, hi = self.limits.get(i, (-180, 180))
            q = self.joint_values[i]
            bar.setValue(round((q - lo) / (hi - lo) * JOINT_BAR_STEPS) if hi > lo else 0)
            unit = tr("unit.mm") if i == 2 else tr("unit.deg")
            val.setText(f"{q:.2f} {unit}")

    # =========================================================
    # CÁC HÀM XỬ LÝ 3D
    # =========================================================
    def sync_3d_state(self, new_joint_values, reset_camera=False):
        self.joint_values = new_joint_values.copy()
        self.update_robot_posture()
        self.refresh_joints()
        self.refresh_tiles()
        # Ép góc nhìn Camera về mặc định (chính diện) trong cùng 1 lần render
        if reset_camera:
            self.plotter.renderer.reset_camera(render=False)

    def load_models(self):
        self.add_link_actors()
        self.update_robot_posture()
        self.reset_view()

    def update_robot_posture(self):
        for i, M in self.compute_link_matrices().items():
            if i in self.actors:
                self.actors[i].user_matrix = M
        self.request_render()

    def setup_navigation_buttons(self):
        self.nav_panel = self.create_navigation_panel()
        # Đặt các nút điều hướng camera vào góc dưới bên phải của khung 3D
        self.layout_3d.addWidget(self.nav_panel, 0, 0, Qt.AlignBottom | Qt.AlignRight)
