import math
import time
import numpy as np
from functools import lru_cache
import pyvista as pv
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, QLabel,
                             QScrollArea, QPushButton, QGridLayout,
                             QFrame, QLineEdit, QSlider, QDoubleSpinBox, QCheckBox, QMessageBox)
from PyQt5.QtCore import Qt, pyqtSignal, QTimer
from ui.view3d import Robot3DMixin, enable_hold_repeat
from ui.widgets.jog_panel import JogPanel
from ui.widgets.splitter import ResizableSplitter
from core.app_logger import get_logger, HoldActionLog
from core.i18n import tr, language_manager, joint_name
from core.theme import theme_manager, set_role, set_state, repolish
from core.user_settings import load_home_point, load_steps, save_step, load_auto_linear, save_auto_linear
from kinematics.motion_profile import HoldRamp, HOLD_GAP_S
from hardware.robot_link import robot_link
from hardware.motor_config import RAIL_CALIB_MIN_MM
from kinematics.collision import collision_guard

@lru_cache(maxsize=None)
def arrow_mesh(direction, scale):
    """Các hệ trục dùng chung lưới mũi tên giống nhau, chỉ tạo 1 lần"""
    return pv.Arrow(direction=direction, scale=scale)

# Style các nút / ô / thanh trượt nằm trong assets/themes/style.qss (vai trò jointBtn, jointEdit, jointSlider...)
# Độ phân giải thanh trượt: 1 đơn vị khớp (° hoặc mm) = SLIDER_SCALE bước -> kéo mượt 0.01
SLIDER_SCALE = 100
# Tốc độ tối đa ở 100 % của mọi thao tác tay trên trang Move (thanh trượt % ở thanh bên nhân vào) – đúng hai con số
# hiện ở thanh bên: khớp quay JOINT_SPEED_DEG, ray GX và TCP đi thẳng LINEAR_SPEED_MM
JOINT_SPEED_DEG = 30.0     # Khớp quay: ◄ ►, Auto, Home, Zero, bước Step Mode
LINEAR_SPEED_MM = 100.0    # Ray GX (◄ ►, Auto, Home, Zero, Step); TCP đi thẳng (X, Y, Z, Auto đi thẳng)
CALIB_JOG_SPEED = 30.0     # Hiệu chỉnh mốc 0: dịch động cơ chậm (°/s hoặc mm/s) – không kẹp giới hạn, không xét va chạm
JOINT_BTN_INTERVAL = 20    # Chu kỳ lặp khi nhấn giữ nút (ms)
JOINT_BTN_SIZE = (42, 34)  # Nút ◄ ► của khớp (rộng, cao – px): đủ to để nhấn giữ chắc tay; ô giá trị cao bằng nút
# Bảng di chuyển tọa độ (X, Y, Z – TCP đi thẳng, giữ hướng): bước mỗi lần lặp ở 100% tốc độ
CART_JOG_STEP_MM = LINEAR_SPEED_MM * JOINT_BTN_INTERVAL / 1000     # 2 mm mỗi 20 ms = 100 mm/s
# TCP được phép trễ sau tư thế tham chiếu tối đa chừng này (gần điểm kỳ dị robot chậm lại rồi bắt kịp);
# vượt quá -> coi như không đi tiếp được theo hướng đó
CART_JOG_MAX_LAG_MM = 8.0
CART_JOG_MAX_LAG_DEG = 3.0
# Step Mode: mỗi lần bấm đi đúng 1 bước (giới hạn ô nhập bước), robot chạy tới đích bước với tốc độ Auto
STEP_LIMITS = {"joint": (0.01, 90.0), "mm": (0.1, 200.0)}
STEP_REFINE_ITERS = 20     # Số lần tinh chỉnh tối đa ở đích của 1 bước toạ độ
STEP_TOL_MM, STEP_TOL_DEG = 0.1, 0.1    # Sai số cho phép khi giải bước toạ độ
STEP_LOG_DELAY_MS = 800    # Sửa ô bước liên tục -> chỉ ghi log giá trị cuối
# Auto với X, Y, Z đi đường thẳng: đường đi chia mỗi LINEAR_DS_MM, mỗi điểm giải bằng bộ bám jog_step;
# TCP lệch khỏi đường thẳng quá LINEAR_TOL (mm / °) -> không đi thẳng được, robot đứng yên
LINEAR_DS_MM = 2.0
LINEAR_TOL_MM, LINEAR_TOL_DEG = 1.0, 1.0
RIGHT_PANEL_WIDTH = 500    # Bề rộng mặc định (nhỏ nhất) của bảng điều khiển bên phải (px); kéo rộng thêm được
AXIS_UNIT = {'x': np.array([1.0, 0, 0]), 'y': np.array([0, 1.0, 0]), 'z': np.array([0, 0, 1.0])}

def joint_label(idx): return joint_name(idx)
def joint_unit(idx): return tr("unit.mm") if idx == 2 else tr("unit.deg")
def fmt_joints(q): return ", ".join(f"{joint_label(i)}={q[i]:.2f}" for i in sorted(q))

# ==========================================
# LỚP GIAO DIỆN MOVE PAGE ĐỘC LẬP
# ==========================================
class MovePage(Robot3DMixin, QWidget):
    # Chế độ cập nhật điểm (mở từ trang Program): người dùng bấm OK / CANCEL trên khung 3D
    teach_confirmed = pyqtSignal()
    teach_cancelled = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.teach_active = False

        # Biến trạng thái
        self.show_joint_frames = False
        self.show_tcp = False
        self._frames_visible = None
        self.targets = {}           # {khớp: giá trị mục tiêu} nhập từ ô, chờ nút Auto
        self.cart_target_pending = False   # Người dùng vừa nhập X, Y, Z -> cần giải động học ngược khi nhấn Auto
        self._jog_ref = None        # Tư thế TCP tham chiếu khi nhấn giữ nút di chuyển tọa độ
        self._jog_q = None          # Góc khớp tương ứng tư thế tham chiếu (để biết robot có bị điều khiển cách khác)
        self.speed_ratio = 1.0      # Tỉ lệ tốc độ Auto và nút ◄ ► (0..1), chỉnh từ thanh trượt % ở sidebar
        self.tcp_pos = np.zeros(3)  # Vị trí TCP hiện tại (mm), cập nhật trong update_robot_posture
        self._drag_start = {}       # Giá trị khớp lúc bắt đầu kéo thanh trượt (để ghi log khi thả)
        self._ik_msg = None         # (khoá ngôn ngữ, tham số, lỗi?) của dòng trạng thái -> dịch lại khi đổi ngôn ngữ
        self.step_mode = False      # False = Basic Mode (nhấn giữ chạy liên tục), True = Step Mode (bấm 1 lần = 1 bước)
        self.steps = load_steps()   # {'joint': °/mm, 'mm': mm} bước của Step Mode (lưu giữa các lần mở)
        self._step_logged = dict(self.steps)    # Giá trị bước đã ghi log lần cuối
        self._step_log_pending = {}             # {loại bước: giá trị trước khi sửa} chờ ghi log
        self._step_log_timer = QTimer(self)
        self._step_log_timer.setSingleShot(True)
        self._step_log_timer.setInterval(STEP_LOG_DELAY_MS)
        self._step_log_timer.timeout.connect(self._log_step_sizes)
        self._step_goal = None      # Tư thế đích của bước đang chạy (bấm liên tiếp -> cộng dồn vào đích này)
        self._ramp = HoldRamp(JOINT_BTN_INTERVAL / 1000)   # Tăng tốc êm khi bắt đầu nhấn giữ, giảm tốc khi gần đích
        self.auto_linear = load_auto_linear()   # Auto với X, Y, Z đi đường thẳng (giữ hướng TCP)
        self._linear = None         # Đường thẳng đang chạy: {'path': [q...], 'length': mm, 's': mm đã đi, 'target': (x,y,z)}
        self._step_timer = QTimer(self)
        self._step_timer.setInterval(JOINT_BTN_INTERVAL)
        self._step_timer.setTimerType(Qt.PreciseTimer)     # Windows: timer thường 20 ms chạy thành ~31 ms
        self._step_timer.timeout.connect(self._step_tick)
        self.log = get_logger("Move")
        self.hold_log = HoldActionLog(self._on_hold_end, parent=self)   # Gom thao tác nhấn giữ thành 1 dòng log
        self.init_robot_config()
        self._safe_q = dict(self.joint_values)   # Tư thế an toàn cuối cùng (không va chạm)
        self._external_pose = False              # True: tư thế nhận từ nơi khác (robot thật, trang Program) – không chặn

        # Nền trang theo theme (style "page" trong assets/themes/style.qss)
        set_role(self, "page")
        self.setAttribute(Qt.WA_StyledBackground, True)
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setSpacing(10)
        # Khung 3D | bảng điều khiển – kéo đường phân cách để đổi kích thước
        self.splitter = ResizableSplitter(Qt.Horizontal, "move")
        main_layout.addWidget(self.splitter)

        # ---------------------------------------------------------
        # KHU VỰC TRÁI: ĐỒ HỌA 3D (PyVista)
        # ---------------------------------------------------------
        mid_container = set_role(QFrame(), "view3d")
        self.mid_layout = QGridLayout(mid_container)
        self.mid_layout.setContentsMargins(0, 0, 0, 0)

        self.plotter = self.create_plotter(mid_container)
        self.mid_layout.addWidget(self.plotter.interactor, 0, 0)
        mid_container.setMinimumWidth(320)
        self.splitter.add(mid_container, stretch=1, ratio=1)

        # ---------------------------------------------------------
        # KHU VỰC PHẢI: BẢNG ĐIỀU KHIỂN
        # ---------------------------------------------------------
        self.right_panel = set_role(QWidget(), "transparent")
        self.right_panel.setMinimumWidth(RIGHT_PANEL_WIDTH)
        self.right_layout = QVBoxLayout(self.right_panel)
        self.right_layout.setContentsMargins(0, 0, 0, 0)
        self.right_layout.setSpacing(10)
        self.splitter.add(self.right_panel)

        self.setup_right_panel_ui()

        # Khởi tạo mô hình và công cụ
        self.setup_studio()
        self.load_models()
        self.setup_navigation_buttons()
        self.setup_top_toolbar()
        self.setup_teach_bar()

        # Đổi ngôn ngữ / theme -> cập nhật ngay
        language_manager().language_changed.connect(self.retranslate_ui)
        theme_manager().theme_changed.connect(self.apply_theme)
        self.retranslate_ui()

    def retranslate_ui(self, *_):
        """Đặt lại toàn bộ chữ theo ngôn ngữ đang chọn"""
        self.btn_basic.setText(tr("move.basic_mode"))
        self.btn_step.setText(tr("move.step_mode"))
        for lbl, key in self.card_titles:
            lbl.setText(tr(key))
        for lbl, key in self.cart_labels:
            lbl.setText(tr(key))
        for i, (lbl_j, lbl_unit) in self.joint_row_labels.items():
            lbl_j.setText(joint_label(i))
            lbl_unit.setText(joint_unit(i))
        for btn, key in self.action_buttons:
            btn.setText(tr(key))
        self.action_buttons[0][0].setToolTip(tr("move.tip_home"))
        self.action_buttons[1][0].setToolTip(tr("move.tip_zero"))
        for widget, key, tip in self.step_texts:
            widget.setText(tr(key))
            widget.setToolTip(tr(tip))
        for i, chip in self.brake_checks.items():
            chip.setText(joint_label(i))
            chip.setToolTip(tr("move.tip_brake_joint"))
        self.btn_brake.setToolTip(tr("move.brake_hint"))
        self.on_brake_changed(robot_link().released)
        self.chk_linear.setText(tr("move.chk_linear"))
        self.chk_linear.setToolTip(tr("move.tip_linear"))
        self.btn_tb_base.setText(tr("move.tb_base"))
        self.btn_tb_tcp.setText(tr("move.tb_tcp"))
        self.lbl_teach_hint.setText(tr("move.teach_hint"))
        self.lbl_teach_ok.setText(tr("move.teach_ok"))
        self.lbl_teach_cancel.setText(tr("move.teach_cancel"))
        self.lbl_ratio_measured.setText(tr("move.ratio_measured"))
        self.spn_ratio_measured.setSuffix(" " + tr("unit.mm"))
        # Đang hiệu chỉnh: đặt lại chữ của thanh OK / CANCEL sau dòng gợi ý chung ở trên
        if self.calib_keys is not None:
            self._apply_calib_controls()
            self._show_zero_calib_text()
        if self.ratio_calib is not None:
            self._apply_calib_controls()
            self._show_ratio_calib_text()
        self.jog_panel.retranslate_ui()
        if self._ik_msg:
            self._show_ik(self._ik_msg[0], self._ik_msg[2], **self._ik_msg[1])

    def apply_theme(self):
        """Phần màu không nằm trong stylesheet: nền khung 3D, mũi tên toạ độ"""
        self.apply_view_theme()
        self.jog_panel.update()

    def _add_card(self, title_key, stretch=0):
        """Thẻ có tiêu đề ở bảng bên phải; trả về (layout nội dung, layout dòng tiêu đề)"""
        card = set_role(QFrame(), "card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(14, 10, 14, 12)
        lay.setSpacing(8)
        header = QHBoxLayout()
        title = set_role(QLabel(), "cardTitle")
        self.card_titles.append((title, title_key))
        header.addWidget(title)
        header.addStretch()
        lay.addLayout(header)
        self.right_layout.addWidget(card, stretch=stretch)
        return lay, header

    def setup_right_panel_ui(self):
        self.card_titles = []           # (nhãn, khoá ngôn ngữ) tiêu đề các thẻ

        # 1. CHỌN CHẾ ĐỘ: nút gạt 2 ô (Basic Mode đang dùng)
        mode_bar = set_role(QFrame(), "modeBar")
        mode_layout = QHBoxLayout(mode_bar)
        mode_layout.setContentsMargins(3, 3, 3, 3)
        mode_layout.setSpacing(0)
        self.btn_basic = set_role(QPushButton(), "modeTab")
        self.btn_step = set_role(QPushButton(), "modeTab")
        self.btn_basic.setProperty("active", True)
        self.btn_step.setProperty("active", False)
        self.btn_basic.clicked.connect(lambda: self.set_step_mode(False))
        self.btn_step.clicked.connect(lambda: self.set_step_mode(True))
        for btn in (self.btn_basic, self.btn_step):
            btn.setCursor(Qt.PointingHandCursor)
            mode_layout.addWidget(btn)
        self.step_widgets = []          # Ô nhập bước: chỉ hiện ở Step Mode
        self.step_texts = []            # (nhãn, khoá chữ, khoá gợi ý)
        self.right_layout.addWidget(mode_bar)

        # 2. VỊ TRÍ TCP: X, Y, Z nằm cùng 1 hàng (nhập được để chạy Auto tới điểm đích)
        cart_layout, cart_header = self._add_card("move.card_tcp")
        self.txt_x, self.txt_y, self.txt_z = QLineEdit("0.00"), QLineEdit("0.00"), QLineEdit("0.00")
        self.txt_rx, self.txt_ry, self.txt_rz = QLineEdit("0.00"), QLineEdit("0.00"), QLineEdit("0.00")

        for txt in [self.txt_x, self.txt_y, self.txt_z, self.txt_rx, self.txt_ry, self.txt_rz]:
            set_role(txt, "coordEdit")
            txt.setReadOnly(True)
            txt.setAlignment(Qt.AlignCenter)
        # X, Y, Z cho phép nhập điểm đích của TCP -> nhấn giữ Auto để chạy tới (động học ngược)
        for txt in [self.txt_x, self.txt_y, self.txt_z]:
            txt.setReadOnly(False)
            txt.textEdited.connect(self.on_cart_target_edited)

        # Nhãn trục / đơn vị (chữ đặt trong retranslate_ui)
        lbl_mm = set_role(QLabel(), "unitLabel")
        cart_header.addWidget(lbl_mm)
        self.cart_labels = [(lbl_mm, "unit.mm")]
        coords = QGridLayout()
        coords.setHorizontalSpacing(10)
        coords.setVerticalSpacing(3)
        for col, (axis_key, txt) in enumerate((("axis.x", self.txt_x), ("axis.y", self.txt_y), ("axis.z", self.txt_z))):
            lbl_axis = set_role(QLabel(), "fieldLabel")
            coords.addWidget(lbl_axis, 0, col)
            coords.addWidget(txt, 1, col)
            self.cart_labels.append((lbl_axis, axis_key))
        cart_layout.addLayout(coords)
        # Auto tới X, Y, Z theo đường thẳng (giữ hướng TCP) thay vì nội suy góc khớp
        self.chk_linear = QCheckBox()
        self.chk_linear.setCursor(Qt.PointingHandCursor)
        self.chk_linear.setChecked(self.auto_linear)
        self.chk_linear.toggled.connect(self.on_linear_toggled)
        cart_layout.addWidget(self.chk_linear)
        self.lbl_ik_status = set_role(QLabel(""), "status")
        self.lbl_ik_status.setAlignment(Qt.AlignCenter)
        self.lbl_ik_status.setWordWrap(True)
        self.lbl_ik_status.hide()
        cart_layout.addWidget(self.lbl_ik_status)
        # RX, RY, RZ chưa hiển thị (giữ ô để dùng sau)

        # 3. CÁC KHỚP: J  ◄ ━━●━━ ►  [giá trị] đơn vị
        joint_card, joint_header = self._add_card("move.card_joints", stretch=1)
        self._add_step_inputs(joint_header, "move.step_joint", "move.tip_step_joint", [("joint", "")])
        scroll = set_role(QScrollArea(), "bare")
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        set_role(scroll.viewport(), "transparent")

        joint_inner = set_role(QWidget(), "transparent")
        joint_layout = QVBoxLayout(joint_inner)
        joint_layout.setContentsMargins(0, 0, 0, 0)
        joint_layout.setSpacing(6)         # Nút ◄ ► cao 34 px: 7 hàng vẫn gọn như trước (28 px, cách 11)

        self.sliders = {}
        self.line_edits = {}
        self.joint_buttons = []         # Nút ◄ ►: Step Mode tắt chế độ nhấn giữ lặp lại
        self.joint_btn_map = {}         # {khớp: (◄, ►)} – hiệu chỉnh mốc 0 chỉ bật nút của khớp đang hiệu chỉnh
        self.calib_keys = None          # Khớp đang hiệu chỉnh mốc 0 (None = không hiệu chỉnh)
        self.ratio_calib = None         # Hiệu chỉnh tỉ số truyền ray: {"start": mm, "ratio": mm/vòng, "error": chữ}
        self.joint_row_labels = {}      # {khớp: (nhãn GX, J1.., nhãn đơn vị)} để đổi chữ khi đổi ngôn ngữ

        for i in range(2, 9):
            min_val, max_val = self.limits.get(i, (-180, 180))
            row_layout = QHBoxLayout()
            row_layout.setSpacing(6)

            lbl_j = set_role(QLabel(), "jointLabel")
            lbl_j.setFixedWidth(26)

            btn_minus = set_role(QPushButton("◄"), "jointBtn")
            btn_minus.setFixedSize(*JOINT_BTN_SIZE)

            slider = set_role(QSlider(Qt.Horizontal), "jointSlider")
            slider.setRange(round(min_val * SLIDER_SCALE), round(max_val * SLIDER_SCALE))
            slider.setSingleStep(SLIDER_SCALE // 10)
            slider.setPageStep(SLIDER_SCALE * 10)
            slider.setValue(0)

            btn_plus = set_role(QPushButton("►"), "jointBtn")
            btn_plus.setFixedSize(*JOINT_BTN_SIZE)

            txt_val = set_role(QLineEdit("0.00"), "jointEdit")
            txt_val.setFixedWidth(72)
            txt_val.setFixedHeight(JOINT_BTN_SIZE[1])
            txt_val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

            lbl_unit = set_role(QLabel(), "unitLabel")
            lbl_unit.setFixedWidth(24)

            for btn in (btn_minus, btn_plus):
                btn.setCursor(Qt.PointingHandCursor)
                self.joint_buttons.append(btn)
                # Nhấn giữ nút -> lặp lại liên tục với bước nhỏ để khớp chạy mượt
                enable_hold_repeat(btn, JOINT_BTN_INTERVAL)

            self.joint_btn_map[i] = (btn_minus, btn_plus)
            # Liên kết tín hiệu đúng chuẩn
            btn_minus.clicked.connect(lambda _, idx=i: self.jog_joint(idx, -1))
            btn_plus.clicked.connect(lambda _, idx=i: self.jog_joint(idx, +1))
            slider.valueChanged.connect(lambda val, idx=i: self.on_slider_change(idx, val))
            slider.sliderPressed.connect(lambda idx=i: self._drag_start.__setitem__(idx, self.joint_values[idx]))
            slider.sliderReleased.connect(lambda idx=i: self.on_slider_released(idx))
            txt_val.textEdited.connect(lambda text, idx=i: self.on_target_edited(idx, text))
            txt_val.returnPressed.connect(lambda idx=i: self.on_textbox_change(idx))

            row_layout.addWidget(lbl_j)
            row_layout.addWidget(btn_minus)
            row_layout.addWidget(slider, stretch=1)
            row_layout.addWidget(btn_plus)
            row_layout.addSpacing(4)
            row_layout.addWidget(txt_val)
            row_layout.addWidget(lbl_unit)

            joint_layout.addLayout(row_layout)
            self.sliders[i] = slider
            self.line_edits[i] = txt_val
            self.joint_row_labels[i] = (lbl_j, lbl_unit)

        joint_layout.addStretch()
        scroll.setWidget(joint_inner)
        joint_card.addWidget(scroll, stretch=1)

        # Nút chức năng ở chân thẻ: Home, Zero và Auto (nhấn giữ để chạy tới mục tiêu); chỉ nổi màu khi đang bấm
        action_layout = QHBoxLayout()
        action_layout.setSpacing(8)
        self.action_buttons = []
        for key in ["move.btn_home", "move.btn_zero", "move.btn_auto"]:
            btn = set_role(QPushButton(), "holdAction")
            btn.setCursor(Qt.PointingHandCursor)
            btn.setMinimumHeight(34)
            self.action_buttons.append((btn, key))
            if key == "move.btn_home":
                # Nhấn giữ -> chạy dần về điểm Home (đặt ở trang Setting), thả ra -> dừng
                enable_hold_repeat(btn, JOINT_BTN_INTERVAL)
                btn.clicked.connect(self.home_step)
            if key == "move.btn_zero":
                # Nhấn giữ -> chạy dần về vị trí 0 (mọi khớp = 0) theo % tốc độ hệ thống, thả ra -> dừng
                enable_hold_repeat(btn, JOINT_BTN_INTERVAL)
                btn.clicked.connect(self.zero_step)
            if key == "move.btn_auto":
                # Nhấn giữ -> chạy dần tới mục tiêu, thả ra -> dừng
                enable_hold_repeat(btn, JOINT_BTN_INTERVAL)
                btn.clicked.connect(self.auto_step)
            action_layout.addWidget(btn)
        joint_card.addLayout(action_layout)

        # 4. BẢNG DI CHUYỂN THEO TỌA ĐỘ: nhấn giữ để TCP đi thẳng X, Y, Z, giữ hướng (động học ngược 7 trục)
        jog_card, jog_header = self._add_card("move.card_jog")
        self._add_step_inputs(jog_header, "move.step_cart", "move.tip_step_cart", [("mm", " " + tr("unit.mm"))])
        self.jog_panel = JogPanel(self.cart_jog, interval_ms=JOINT_BTN_INTERVAL)
        jog_card.addWidget(self.jog_panel)

        # 5. THẢ ĐỘNG CƠ (KÉO TAY): 1 hàng gọn – nút Thả / Giữ động cơ + chọn khớp; chỉ hiện khi chạy robot thật
        self.brake_card = set_role(QFrame(), "card")
        brake_lay = QVBoxLayout(self.brake_card)
        brake_lay.setContentsMargins(10, 6, 10, 6)
        brake_lay.setSpacing(4)
        row = QHBoxLayout()
        row.setSpacing(4)
        self.btn_brake = set_role(QPushButton(), "brakeBtn")
        self.btn_brake.setCursor(Qt.PointingHandCursor)
        self.btn_brake.clicked.connect(self.toggle_brake)
        row.addWidget(self.btn_brake)
        row.addSpacing(6)
        self.brake_checks = {}              # Nút chọn khớp (bật = khớp sẽ được thả lực)
        for i in range(2, 9):
            chip = set_role(QPushButton(), "jointChip")
            chip.setCheckable(True)
            chip.setChecked(True)
            chip.setCursor(Qt.PointingHandCursor)
            chip.toggled.connect(self.on_brake_selection)
            row.addWidget(chip)
            self.brake_checks[i] = chip
        row.addStretch()
        brake_lay.addLayout(row)
        self.lbl_brake_status = set_role(QLabel(), "status")     # Chỉ hiện khi có lỗi
        self.lbl_brake_status.setWordWrap(True)
        self.lbl_brake_status.hide()
        brake_lay.addWidget(self.lbl_brake_status)
        self.right_layout.addWidget(self.brake_card)
        self.brake_card.setVisible(robot_link().is_real)
        robot_link().state_changed.connect(self.on_link_state_brake)
        robot_link().state_changed.connect(lambda *_: self._apply_calib_controls())    # Khoá / mở thanh trượt
        robot_link().brake_changed.connect(self.on_brake_changed)
        robot_link().feedback.connect(self.on_link_feedback_calib)

    def _add_step_inputs(self, header, label_key, tip_key, kinds):
        """Nhãn + ô nhập bước ở dòng tiêu đề thẻ (chỉ hiện ở Step Mode)"""
        lbl = set_role(QLabel(), "unitLabel")
        self.step_texts.append((lbl, label_key, tip_key))
        header.addWidget(lbl)
        self.step_widgets.append(lbl)
        for kind, suffix in kinds:
            lo, hi = STEP_LIMITS[kind]
            spin = set_role(QDoubleSpinBox(), "stepSpin")
            spin.setRange(lo, hi)
            spin.setDecimals(2 if kind == "joint" else 1)
            spin.setSingleStep(0.5 if kind == "joint" else 1.0)
            spin.setSuffix(suffix)
            spin.setValue(min(hi, max(lo, self.steps[kind])))
            spin.setFixedWidth(84)
            spin.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            spin.valueChanged.connect(lambda v, k=kind: self._on_step_changed(k, v))
            header.addWidget(spin)
            self.step_widgets.append(spin)
        for w in self.step_widgets[-len(kinds) - 1:]:
            w.hide()

    # =========================================================
    # CHẾ ĐỘ BASIC / STEP
    # =========================================================
    def set_step_mode(self, on):
        if on == self.step_mode:
            return
        self.step_mode = on
        self._cancel_step()
        for btn, active in ((self.btn_basic, not on), (self.btn_step, on)):
            btn.setProperty("active", active)
            repolish(btn)
        for w in self.step_widgets:
            w.setVisible(on)
        # Step Mode: bấm 1 lần = 1 bước -> tắt lặp lại khi nhấn giữ của nút ◄ ► và mũi tên toạ độ
        for btn in self.joint_buttons:
            btn.setAutoRepeat(not on)
        self.jog_panel.set_hold_repeat(not on)
        self.log.info(tr("log.move.mode", mode=tr("move.step_mode" if on else "move.basic_mode")))

    def _on_step_changed(self, kind, value):
        self.steps[kind] = value
        save_step(kind, value)
        # Bấm giữ mũi tên ô bước -> chỉ ghi log giá trị cuối (sau STEP_LOG_DELAY_MS không đổi nữa)
        self._step_log_pending.setdefault(kind, self._step_logged.get(kind, value))
        self._step_log_timer.start()

    def _log_step_sizes(self):
        for kind, old in self._step_log_pending.items():
            new = self.steps[kind]
            if abs(new - old) > 1e-9:
                self.log.info(tr("log.move.step_size_joint" if kind == "joint" else "log.move.step_size_cart",
                                 old=old, new=new))
            self._step_logged[kind] = new
        self._step_log_pending = {}

    def _step_base(self):
        """Bước mới tính từ đích của bước đang chạy (bấm liên tiếp cộng dồn), nếu không thì từ tư thế hiện tại"""
        return dict(self._step_goal) if self._step_goal else dict(self.joint_values)

    def step_joint(self, idx, direction):
        """Step Mode: khớp idx đi đúng 1 bước theo chiều direction"""
        goal = self._step_base()
        before = goal[idx]
        goal[idx] = self.clamp_joint(idx, before + direction * self.steps["joint"])
        self.targets.pop(idx, None)
        self.cart_target_pending = False
        if abs(goal[idx] - before) < 1e-9:
            self._show_ik("move.step_limit", error=True)
            return
        self.show_ik_status("")
        self.log.info(tr("log.move.step_joint", joint=joint_label(idx), arrow="►" if direction > 0 else "◄",
                         a=before, b=goal[idx], unit=joint_unit(idx)))
        self._start_step(goal)

    def step_cart(self, axis, sign):
        """Step Mode: TCP tịnh tiến đúng 1 bước (mm) theo trục X, Y, Z của hệ gốc, giữ nguyên hướng"""
        base = self._step_base()
        T0 = self.kinematics.tcp_pose(base).copy()
        amount = sign * self.steps["mm"]

        def pose_at(f):
            """Tư thế TCP sau khi đi được tỉ lệ f của bước"""
            T = T0.copy()
            T[:3, 3] += AXIS_UNIT[axis] * amount * f
            return T

        # Chia bước thành các bước nhỏ như khi nhấn giữ (2 mm) để bộ giải bám đường đi, rồi tinh chỉnh ở đích
        n = max(1, math.ceil(abs(amount) / CART_JOG_STEP_MM))
        q, pos_err, rot_err = base, 0.0, 0.0
        for k in range(1, n + 1):
            q, pos_err, rot_err = self.kinematics.jog_step(q, pose_at(k / n))
        T = pose_at(1.0)
        for _ in range(STEP_REFINE_ITERS):
            if pos_err < 0.02 and rot_err < 0.02:
                break
            q, pos_err, rot_err = self.kinematics.jog_step(q, T)
        self._clear_targets()
        self.cart_target_pending = False
        label = axis.upper() + ("+" if sign > 0 else "-")
        if pos_err > STEP_TOL_MM or rot_err > STEP_TOL_DEG:
            self._show_ik("move.step_blocked", error=True)
            self.log.warning(tr("log.move.step_blocked", axis=label, pos=pos_err, rot=rot_err))
            return
        self.show_ik_status("")
        x, y, z = T[:3, 3]
        self.log.info(tr("log.move.step_cart", axis=label, x=x, y=y, z=z))
        self._start_step(q)

    def _start_step(self, goal):
        self._step_goal = goal
        if not self._step_timer.isActive():
            self._step_timer.start()

    def _step_tick(self):
        """Robot chạy tới đích của bước với tốc độ khớp (theo % tốc độ), tăng / giảm tốc êm"""
        if self._step_goal is None or self._move_toward(self._step_goal, ramp_key=('step',)):
            self._cancel_step()

    def _cancel_step(self):
        self._step_timer.stop()
        self._step_goal = None

    def _clear_targets(self):
        """Huỷ mục tiêu Auto (góc khớp) và đường thẳng đang chạy"""
        self.targets.clear()
        self._linear = None

    def stop_motion(self):
        """DỪNG KHẨN CẤP: huỷ Auto, đường thẳng, bước Step Mode đang chạy"""
        self._cancel_step()
        self._clear_targets()
        self.cart_target_pending = False
        self._ramp.reset()
        self.hold_log.finish()

    def on_linear_toggled(self, on):
        self.auto_linear = bool(on)
        save_auto_linear(on)
        self.cart_target_pending = self.cart_target_pending or self._linear is not None
        self._linear = None
        self.log.info(tr("log.move.linear_mode", state=tr("common.on") if on else tr("common.off")))

    # =========================================================
    # LOGIC ĐIỀU KHIỂN & ĐỘNG HỌC
    # =========================================================
    def joint_speed(self, idx):
        """Tốc độ tối đa của khớp idx ở % tốc độ hiện tại: °/s (khớp quay) hoặc mm/s (ray GX)"""
        return (LINEAR_SPEED_MM if idx == 2 else JOINT_SPEED_DEG) * self.speed_ratio

    def _move_toward(self, goal, ramp_key):
        """
        Các khớp cùng tiến về goal và tới nơi cùng lúc (đồng bộ theo thời gian); True = đã tới.
        Mỗi khớp không vượt tốc độ của nó (khớp quay JOINT_SPEED_DEG °/s, ray LINEAR_SPEED_MM mm/s, nhân % tốc độ):
        khớp cần lâu nhất quyết định thời gian, các khớp khác chạy chậm hơn theo tỉ lệ – không lấy mm của ray so
        thẳng với độ của khớp quay. Tốc độ tăng dần lúc bắt đầu nhấn và giảm dần khi gần đích (hồ sơ hình thang)
        """
        diffs = {idx: tgt - self.joint_values[idx] for idx, tgt in goal.items()}
        # Thời gian còn lại nếu mọi khớp chạy hết tốc độ (s) – đơn vị chung cho độ và mm
        need = max((abs(d) / max(self.joint_speed(idx), 1e-9) for idx, d in diffs.items()), default=0.0)
        # Hồ sơ hình thang trên "thời gian chạy hết tốc độ": vận tốc chuẩn hoá 1 = mọi khớp ở tốc độ tối đa của nó
        step = self._ramp.step(ramp_key, 1.0, remaining=need) if need > 1e-12 else 0.0
        reached = need <= step + 1e-12
        if reached:
            self.apply_joint_values(dict(goal))
        else:
            ratio = step / need
            self.apply_joint_values({idx: self.joint_values[idx] + d * ratio for idx, d in diffs.items()})
        self.update_robot_posture()
        return reached

    def home_step(self):
        """Nút Home (nhấn giữ): mỗi chu kỳ tiến 1 bước về điểm Home theo % tốc độ, thả nút thì dừng"""
        self._cancel_step()
        self._clear_targets()
        self.cart_target_pending = False
        self.show_ik_status("")
        session = self.hold_log.tick(('home',), self._log_home_start)
        self._move_toward(session['home'], ramp_key=('home',))

    def zero_point(self):
        """Vị trí 0 của nút Zero: mọi khớp bằng 0 (kẹp trong giới hạn khớp, vd. ray GX khi 0 mm nằm ngoài hành trình)"""
        return {i: self.clamp_joint(i, 0.0) for i in self.joint_values}

    def zero_step(self):
        """Nút Zero (nhấn giữ): mỗi chu kỳ tiến 1 bước về vị trí 0 theo % tốc độ hệ thống (như Home), thả nút thì dừng"""
        self._cancel_step()
        self._clear_targets()
        self.cart_target_pending = False
        self.show_ik_status("")
        session = self.hold_log.tick(('zero',), self._log_zero_start)
        self._move_toward(session['zero'], ramp_key=('zero',))

    def on_slider_change(self, idx, raw):
        self._cancel_step()
        val = raw / SLIDER_SCALE
        self.line_edits[idx].setText(f"{val:.2f}")
        self.joint_values[idx] = val
        # Điều khiển tay (kéo slider, nút ◄ ►) -> huỷ mục tiêu đang chờ của khớp đó và mục tiêu X, Y, Z
        self.targets.pop(idx, None)
        self._linear = None
        self.cart_target_pending = False
        self.update_robot_posture()

    def on_slider_released(self, idx):
        start = self._drag_start.pop(idx, None)
        if start is not None and abs(start - self.joint_values[idx]) > 1e-9:
            self.log.info(tr("log.move.slider", joint=joint_label(idx), a=start, b=self.joint_values[idx], unit=joint_unit(idx)))

    def apply_limits(self):
        """Giới hạn khớp đổi (hành trình ray GX ở trang Setting) -> cập nhật dải các thanh trượt"""
        for i, slider in self.sliders.items():
            lo, hi = self.limits[i]
            slider.blockSignals(True)
            slider.setRange(round(lo * SLIDER_SCALE), round(hi * SLIDER_SCALE))
            slider.blockSignals(False)
        self.apply_joint_values(dict(self.joint_values))

    def clamp_joint(self, idx, val):
        min_val, max_val = self.limits.get(idx, (-180, 180))
        return max(min_val, min(max_val, val))

    def on_target_edited(self, idx, text):
        """Người dùng gõ vào ô -> chỉ ghi nhận mục tiêu, robot chưa chạy"""
        self.cart_target_pending = False
        try:
            self.targets[idx] = self.clamp_joint(idx, float(text))
        except ValueError:
            self.targets.pop(idx, None)

    def on_cart_target_edited(self, _text):
        """Người dùng gõ X, Y, Z -> chờ nhấn Auto mới giải động học ngược (mục tiêu khớp cũ bị thay thế)"""
        self.cart_target_pending = True
        self._clear_targets()
        self.show_ik_status("")

    def show_ik_status(self, text, error=False):
        # Gọi mỗi chu kỳ 20 ms -> chỉ cập nhật khi nội dung đổi
        if not text:
            self._ik_msg = None
        if (text, error) == getattr(self, '_ik_status', None): return
        self._ik_status = (text, error)
        self.lbl_ik_status.setText(text)
        set_state(self.lbl_ik_status, "error" if error else "ok")     # Màu đỏ / xanh theo theme
        self.lbl_ik_status.setVisible(bool(text))

    def _show_ik(self, key, error=False, **kwargs):
        """Hiện dòng trạng thái theo khoá ngôn ngữ (nhớ khoá để dịch lại khi đổi ngôn ngữ)"""
        self.show_ik_status(tr(key, **kwargs), error)
        self._ik_msg = (key, kwargs, error)

    def solve_cart_target(self):
        """Giải động học ngược 7 trục cho điểm X, Y, Z đã nhập -> đặt làm mục tiêu cho các khớp"""
        self.cart_target_pending = False
        try:
            target = [float(t.text()) for t in (self.txt_x, self.txt_y, self.txt_z)]
        except ValueError:
            self._show_ik("move.ik_invalid", error=True)
            self.log.warning(tr("log.move.ik_invalid", x=self.txt_x.text(), y=self.txt_y.text(), z=self.txt_z.text()))
            return
        gap = self.kinematics.reach_gap(target, dict(self.joint_values))     # Tính cả tuỳ chọn ray (khoá / quãng tối đa)
        if gap > 0:
            self._show_ik("move.ik_out_of_reach", error=True, gap=gap)
            self.log.warning(tr("log.move.ik_out", x=target[0], y=target[1], z=target[2], gap=gap))
            return
        if self.auto_linear:
            self.plan_linear(target)
            return
        t0 = time.perf_counter()
        QApplication.setOverrideCursor(Qt.WaitCursor)   # Giải có thể mất vài trăm ms khi phải thử lại
        try:
            q, ok, pos_err, _ = self.kinematics.inverse(target, q_init=dict(self.joint_values))
        finally:
            QApplication.restoreOverrideCursor()
        ms = (time.perf_counter() - t0) * 1000
        if not ok:
            self._show_ik("move.ik_fail", error=True, err=pos_err)
            self.log.warning(tr("log.move.ik_fail", x=target[0], y=target[1], z=target[2], err=pos_err, ms=ms))
            return
        self.targets = q
        self._show_ik("move.ik_solved")
        self.log.info(tr("log.move.ik_ok", x=target[0], y=target[1], z=target[2], joints=fmt_joints(q), ms=ms))

    def plan_linear(self, target):
        """
        Auto đi thẳng: chia đoạn thẳng từ TCP hiện tại tới X, Y, Z thành các điểm cách nhau LINEAR_DS_MM,
        giữ nguyên hướng TCP, giải từng điểm bằng bộ bám jog_step (như nhấn giữ mũi tên) -> danh sách tư thế khớp.
        Tính trước cả đường: không đi thẳng được (giới hạn khớp, kỳ dị) thì báo ngay, robot đứng yên.
        """
        t0 = time.perf_counter()
        q = dict(self.joint_values)
        T0 = self.kinematics.tcp_pose(q)
        p0, p1 = T0[:3, 3].copy(), np.asarray(target, dtype=float)
        length = float(np.linalg.norm(p1 - p0))
        n = max(1, math.ceil(length / LINEAR_DS_MM))
        path, failed_at = [dict(q)], None
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            for k in range(1, n + 1):
                T = T0.copy()
                T[:3, 3] = p0 + (p1 - p0) * (k / n)
                q, pos_err, rot_err = self.kinematics.jog_step(q, T, max_joint_step_deg=3.0)
                if k == n:          # Điểm cuối: tinh chỉnh để TCP trùng đích
                    for _ in range(STEP_REFINE_ITERS):
                        if pos_err < 0.02 and rot_err < 0.02:
                            break
                        q, pos_err, rot_err = self.kinematics.jog_step(q, T, max_joint_step_deg=3.0)
                if pos_err > LINEAR_TOL_MM or rot_err > LINEAR_TOL_DEG:
                    failed_at = length * (k - 1) / n
                    break
                path.append(dict(q))
        finally:
            QApplication.restoreOverrideCursor()
        ms = (time.perf_counter() - t0) * 1000
        x, y, z = p1
        if failed_at is not None:
            self._show_ik("move.linear_fail", error=True, d=failed_at)
            self.log.warning(tr("log.move.linear_fail", x=x, y=y, z=z, d=failed_at, ms=ms))
            return
        self._linear = {'path': path, 'length': length, 's': 0.0, 'target': (x, y, z)}
        self._show_ik("move.linear_ready", length=length)
        self.log.info(tr("log.move.linear_ok", x=x, y=y, z=z, length=length, n=n, ms=ms))

    def _linear_step(self):
        """Một chu kỳ đi thẳng: tiến quãng s theo tốc độ TCP (tăng / giảm tốc êm); True = đã tới đích"""
        lin = self._linear
        path, length = lin['path'], lin['length']
        v_max = CART_JOG_STEP_MM * self.speed_ratio / self._ramp.dt       # mm/s như khi nhấn giữ mũi tên
        lin['s'] = min(length, lin['s'] + self._ramp.step(('auto_linear',), v_max, remaining=length - lin['s']))
        f = (lin['s'] / length) * (len(path) - 1) if length > 1e-9 else len(path) - 1
        i = min(int(f), len(path) - 2) if len(path) > 1 else 0
        if len(path) == 1:
            q = path[0]
        else:
            w = f - i
            q = {j: path[i][j] + (path[i + 1][j] - path[i][j]) * w for j in path[i]}
        self.apply_joint_values(q)
        self.update_robot_posture()
        if self._linear is None:       # Bị huỷ trong lúc cập nhật (vd. va chạm -> khóa)
            return False
        return lin['s'] >= length - 1e-9

    def on_textbox_change(self, idx):
        """Nhấn Enter -> chuẩn hoá giá trị mục tiêu hiển thị (chạy bằng nút Auto)"""
        if idx in self.targets:
            self.line_edits[idx].setText(f"{self.targets[idx]:.2f}")
            self.log.info(tr("log.move.target", joint=joint_label(idx), value=self.targets[idx], unit=joint_unit(idx)))
        else:
            self.line_edits[idx].setText(f"{self.joint_values[idx]:.2f}")

    def set_speed_percent(self, pct):
        self.speed_ratio = pct / 100

    def jog_joint(self, idx, direction):
        """Nút ◄ ►: bước nhảy tỉ lệ theo % tốc độ (tối thiểu 1 nấc slider); Step Mode -> đi đúng 1 bước"""
        if self.calib_keys is not None:
            # Hiệu chỉnh mốc 0: dịch thẳng động cơ thật của khớp đang hiệu chỉnh (tương đối), mô hình giữ tư thế 0
            if idx in self.calib_keys:
                step = self.steps["joint"] if self.step_mode else \
                    self._ramp.step(('calib', idx, direction), CALIB_JOG_SPEED * self.speed_ratio)
                robot_link().calib_jog(idx, direction * step)
            return
        if self.step_mode:
            self.step_joint(idx, direction)
            return
        self.hold_log.tick(('joint', idx, direction), lambda: self.joint_values[idx])
        # Tốc độ tăng dần từ 0 lúc bắt đầu nhấn (không giật), tối thiểu 1 nấc thanh trượt
        dist = self._ramp.step(('joint', idx, direction), self.joint_speed(idx))
        # JOG đi qua cùng luồng đặt vị trí như các thao tác khác; không đổi mode hay ngắt lực.
        step = max(1, round(dist * SLIDER_SCALE))
        self.sliders[idx].setValue(self.sliders[idx].value() + direction * step)

    def auto_step(self):
        """Một bước nội suy: các khớp cùng tiến về mục tiêu và tới nơi cùng lúc"""
        self._cancel_step()
        if self.cart_target_pending:
            self.solve_cart_target()          # Tự ghi log thành công / thất bại
            if not self.targets and self._linear is None:
                self.hold_log.tick(('auto_idle',), lambda: None)
                return
        if not self.targets and self._linear is None:
            if self.hold_log.key == ('auto',):
                self.hold_log.tick(('auto',), dict)    # Đã tới đích nhưng vẫn giữ nút -> không ghi thêm
            else:
                self.hold_log.tick(('auto_idle',), self._log_auto_no_target)
            return
        self.hold_log.tick(('auto',), self._log_auto_start)
        if self._linear is not None:
            if self._linear_step():
                self._linear = None
                self.show_ik_status("")     # Đã tới đích
        elif self._move_toward(self.targets, ramp_key=('auto',)):
            self._clear_targets()
            self.show_ik_status("")     # Đã tới đích

    def set_external_joints(self, values):
        """Nhận tư thế robot từ trang khác (vd. sau khi chạy chương trình ở trang Program)"""
        if self.calib_keys is not None:
            values = {**values, **{k: 0.0 for k in self.calib_keys}}    # Hiệu chỉnh mốc 0: mô hình giữ tư thế 0
        self._cancel_step()
        self._clear_targets()
        self.cart_target_pending = False
        self.show_ik_status("")
        self.apply_joint_values(values)
        self._external_pose = True
        try:
            self.update_robot_posture()
        finally:
            self._external_pose = False

    def apply_joint_values(self, values):
        """Cập nhật góc khớp + slider + ô hiển thị mà không kích hoạt on_slider_change"""
        for idx, val in values.items():
            self.joint_values[idx] = val
            # Chỉ ghi vào ô / thanh trượt khi giá trị hiển thị đổi (mỗi lần vẽ lại widget đều tốn thời gian)
            text, pos = f"{val:.2f}", round(val * SLIDER_SCALE)
            if self.line_edits[idx].text() != text:
                self.line_edits[idx].setText(text)
            if self.sliders[idx].value() != pos:
                self.sliders[idx].blockSignals(True)
                self.sliders[idx].setValue(pos)
                self.sliders[idx].blockSignals(False)

    def cart_jog(self, axis, sign):
        """
        Một bước di chuyển TCP theo hệ gốc: 'x','y','z' tịnh tiến (giữ nguyên hướng).
        Tư thế tham chiếu được cộng dồn riêng để sai số giải động học ngược không tích luỹ.
        """
        if self.step_mode:
            self.step_cart(axis, sign)
            return
        session = self.hold_log.tick(('cart', axis, sign), lambda: {'p': self.tcp_pos.copy(), 'warned': False})
        self._clear_targets()
        self.cart_target_pending = False
        # Lần nhấn mới (nghỉ > 3 chu kỳ) hoặc robot đã bị điều khiển cách khác -> lấy tư thế thực tế làm tham chiếu,
        # tránh robot "giật" về phần trễ còn sót của lần nhấn trước
        now = time.monotonic()
        new_press = now - getattr(self, '_jog_last_time', 0.0) > HOLD_GAP_S
        self._jog_last_time = now
        if new_press or self._jog_ref is None or self._jog_q != self.joint_values:
            self._jog_ref = self.kinematics.tcp_pose(self.joint_values)

        ref = self._jog_ref.copy()
        # Hệ số bước: tăng dần 0..1 lúc bắt đầu nhấn, nhân thêm (thời gian thực từ lần trước / chu kỳ) -> tốc độ TCP đúng
        ramp = self._ramp.step(('cart', axis, sign), 1.0) / self._ramp.dt
        ref[:3, 3] += AXIS_UNIT[axis] * sign * CART_JOG_STEP_MM * self.speed_ratio * ramp

        # Giới hạn tốc độ khớp 2° mỗi chu kỳ 20 ms (100 °/s): chu kỳ thực dài hơn -> cho đi xa hơn tương ứng
        q, pos_err, rot_err = self.kinematics.jog_step(
            self.joint_values, ref, max_joint_step_deg=2.0 * self._ramp.last_dt / self._ramp.dt)
        self.apply_joint_values(q)
        self._jog_q = dict(self.joint_values)
        if pos_err < CART_JOG_MAX_LAG_MM and rot_err < CART_JOG_MAX_LAG_DEG:
            # Bám được (có thể trễ một chút, chu kỳ sau bắt kịp) -> tham chiếu tiếp tục tiến
            self._jog_ref = ref
            self.show_ik_status("")
        else:
            # Trễ quá nhiều (chạm giới hạn khớp / điểm kỳ dị): giữ nguyên tham chiếu cũ
            # để sai lệch không dồn lại, robot đứng ở vị trí tốt nhất có thể
            self._show_ik("move.jog_blocked", error=True)
            if not session['warned']:
                session['warned'] = True
                self.log.warning(tr("log.move.jog_blocked", axis=axis.upper() + ("+" if sign > 0 else "-"),
                                    joints=fmt_joints(self.joint_values)))
        self.update_robot_posture()

    # =========================================================
    # GHI LOG THAO TÁC NHẤN GIỮ
    # =========================================================
    def _log_auto_start(self):
        if self._linear is not None:
            x, y, z = self._linear['target']
            self.log.info(tr("log.move.linear_start", x=x, y=y, z=z, pct=round(self.speed_ratio * 100)))
        else:
            self.log.info(tr("log.move.auto_start", joints=fmt_joints(self.targets), pct=round(self.speed_ratio * 100)))
        return {}

    def _log_home_start(self):
        home = {i: self.clamp_joint(i, v) for i, v in load_home_point().items()}
        self.log.info(tr("log.move.home_start", joints=fmt_joints(home), pct=round(self.speed_ratio * 100)))
        return {'home': home}

    def _log_zero_start(self):
        zero = self.zero_point()
        self.log.info(tr("log.move.zero_start", joints=fmt_joints(zero), pct=round(self.speed_ratio * 100)))
        return {'zero': zero}

    def _log_auto_no_target(self):
        self.log.info(tr("log.move.auto_none"))

    def _on_hold_end(self, key, data):
        """Người dùng thả nút (hoặc chuyển thao tác khác) -> ghi 1 dòng tổng kết"""
        kind = key[0]
        if kind == 'joint':
            _, idx, direction = key
            self.log.info(tr("log.move.joint_jog", joint=joint_label(idx), arrow="►" if direction > 0 else "◄",
                             a=data, b=self.joint_values[idx], unit=joint_unit(idx)))
        elif kind == 'cart':
            _, axis, sign = key
            (x0, y0, z0), (x1, y1, z1) = data['p'], self.tcp_pos
            self.log.info(tr("log.move.cart_jog", axis=axis.upper() + ("+" if sign > 0 else "-"),
                             x0=x0, y0=y0, z0=z0, x1=x1, y1=y1, z1=z1))
        elif kind in ('home', 'zero'):
            if all(abs(self.joint_values[i] - v) < 1e-6 for i, v in data[kind].items()):
                self.log.info(tr(f"log.move.{kind}_done"))
            else:
                self.log.info(tr(f"log.move.{kind}_stopped", joints=fmt_joints(self.joint_values)))
        elif kind == 'auto':
            if self.targets or self._linear is not None:
                self.log.info(tr("log.move.auto_stopped", joints=fmt_joints(self.joint_values)))
            else:
                x, y, z = self.tcp_pos
                self.log.info(tr("log.move.auto_done", x=x, y=y, z=z))

    # =========================================================
    # HÀM XỬ LÝ 3D (PYVISTA)
    # =========================================================
    def setup_navigation_buttons(self):
        self.nav_panel = self.create_navigation_panel()
        self.mid_layout.addWidget(self.nav_panel, 0, 0, Qt.AlignBottom | Qt.AlignRight)

    def add_frame_axes(self, name_prefix, scale=120):
        x = self.plotter.add_mesh(arrow_mesh((1,0,0), scale), color='red', name=f'{name_prefix}_x')
        y = self.plotter.add_mesh(arrow_mesh((0,1,0), scale), color='green', name=f'{name_prefix}_y')
        z = self.plotter.add_mesh(arrow_mesh((0,0,1), scale), color='blue', name=f'{name_prefix}_z')
        x.SetVisibility(False); y.SetVisibility(False); z.SetVisibility(False)
        return {'x': x, 'y': y, 'z': z}

    def load_models(self):
        self.add_link_actors()

        self.joint_axes = {}
        for i in range(1, 9):
            self.joint_axes[i] = self.add_frame_axes(f'joint_{i}', scale=120)
        self.tcp_axes = self.add_frame_axes('tcp', scale=180)

        self.update_robot_posture()
        self.reset_view()

    def setup_top_toolbar(self):
        self.top_toolbar = set_role(QWidget(), "transparent")
        toolbar_layout = QHBoxLayout(self.top_toolbar)
        toolbar_layout.setContentsMargins(12, 12, 0, 0)
        toolbar_layout.setSpacing(8)

        self.btn_tb_base = set_role(QPushButton(), "viewToggle")
        self.btn_tb_base.setFixedSize(45, 45)
        self.btn_tb_base.setCheckable(True)
        self.btn_tb_base.toggled.connect(self.toggle_toolbar_frames)

        self.btn_tb_tcp = set_role(QPushButton(), "viewToggle")
        self.btn_tb_tcp.setFixedSize(45, 45)
        self.btn_tb_tcp.setCheckable(True)
        self.btn_tb_tcp.toggled.connect(self.toggle_toolbar_frames)

        toolbar_layout.addWidget(self.btn_tb_base); toolbar_layout.addWidget(self.btn_tb_tcp); toolbar_layout.addStretch()
        self.mid_layout.addWidget(self.top_toolbar, 0, 0, Qt.AlignTop | Qt.AlignLeft)

    # =========================================================
    # CHẾ ĐỘ CẬP NHẬT ĐIỂM (OK / CANCEL)
    # =========================================================
    def setup_teach_bar(self):
        self.teach_bar = set_role(QFrame(), "teachBar")
        lay = QVBoxLayout(self.teach_bar)
        lay.setContentsMargins(24, 10, 24, 10)
        lay.setSpacing(4)
        self.lbl_teach = set_role(QLabel(), "teachTitle")
        self.lbl_teach.setAlignment(Qt.AlignCenter)
        self.lbl_teach_hint = set_role(QLabel(), "hint")
        self.lbl_teach_hint.setAlignment(Qt.AlignCenter)
        lay.addWidget(self.lbl_teach)
        lay.addWidget(self.lbl_teach_hint)
        # Hiệu chỉnh tỉ số truyền ray: ô nhập quãng ray đo thật bằng thước (chỉ hiện ở chế độ này)
        self.ratio_row = set_role(QWidget(), "transparent")
        ratio_lay = QHBoxLayout(self.ratio_row)
        ratio_lay.setContentsMargins(0, 2, 0, 2)
        ratio_lay.addStretch()
        self.lbl_ratio_measured = set_role(QLabel(), "fieldLabel")
        self.spn_ratio_measured = QDoubleSpinBox()
        self.spn_ratio_measured.setRange(0.0, 5000.0)
        self.spn_ratio_measured.setDecimals(2)
        self.spn_ratio_measured.setSingleStep(0.5)
        self.spn_ratio_measured.setFixedWidth(110)
        self.spn_ratio_measured.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        ratio_lay.addWidget(self.lbl_ratio_measured)
        ratio_lay.addWidget(self.spn_ratio_measured)
        ratio_lay.addStretch()
        self.ratio_row.hide()
        lay.addWidget(self.ratio_row)
        row = QHBoxLayout()
        row.setSpacing(80)
        row.addStretch()
        col_ok, self.lbl_teach_ok = self._make_round_action("✓", self.teach_confirmed.emit)
        col_cancel, self.lbl_teach_cancel = self._make_round_action("✕", self.teach_cancelled.emit)
        row.addLayout(col_ok)
        row.addLayout(col_cancel)
        row.addStretch()
        lay.addLayout(row)
        self.teach_bar.hide()
        self.mid_layout.addWidget(self.teach_bar, 0, 0, Qt.AlignBottom | Qt.AlignHCenter)

    @staticmethod
    def _make_round_action(symbol, slot):
        """Nút tròn + chữ bên dưới; trả về (layout, nhãn chữ) để đổi chữ khi đổi ngôn ngữ"""
        col = QVBoxLayout()
        col.setSpacing(2)
        btn = set_role(QPushButton(symbol), "roundAction")
        btn.setFixedSize(48, 48)
        btn.setCursor(Qt.PointingHandCursor)
        btn.clicked.connect(slot)
        lbl = set_role(QLabel(), "caption")
        lbl.setAlignment(Qt.AlignCenter)
        col.addWidget(btn, alignment=Qt.AlignHCenter)
        col.addWidget(lbl)
        return col, lbl

    def begin_teach(self, title):
        self.teach_active = True
        self.lbl_teach.setText(title)
        self.teach_bar.show()
        self.teach_bar.raise_()

    def end_teach(self):
        self.teach_active = False
        self.teach_bar.hide()

    # =========================================================
    # HIỆU CHỈNH MỐC 0 (mở từ trang Setting, robot thật đang giữ lực)
    #   Mô hình 3D hiện tư thế 0 (đứng thẳng) của các khớp đang hiệu chỉnh làm mẫu; chỉ nút ◄ ► của các khớp đó
    #   bật, dịch động cơ thật (tương đối). Đưa robot thật về đúng tư thế như mô hình rồi bấm OK
    # =========================================================
    def begin_zero_calib(self, keys):
        self.stop_motion()
        self.calib_keys = set(keys)
        self.teach_active = True
        self.set_external_joints(robot_link().robot_pose() or dict(self.joint_values))
        self.refresh_link_colors()          # Khâu đang hiệu chỉnh tô xanh lá
        self._apply_calib_controls()
        self._show_zero_calib_text()
        self.teach_bar.show()
        self.teach_bar.raise_()
        self.request_render()

    def end_zero_calib(self):
        if self.calib_keys is None:
            return
        self.calib_keys = None
        self.teach_active = False
        self.teach_bar.hide()
        self.refresh_link_colors()          # Về màu người dùng chọn
        self._apply_calib_controls()
        pose = robot_link().robot_pose()
        if pose:
            self.set_external_joints(pose)
        self.request_render()

    def _apply_calib_controls(self):
        """Đang hiệu chỉnh mốc 0: khoá mọi nút điều khiển trừ ◄ ► của khớp đang hiệu chỉnh.
        Đang hiệu chỉnh tỉ số truyền ray (chỉ khi chạy robot thật): chỉ để lại điều khiển của GX (◄ ►, ô đích + Auto,
        Basic / Step). Thanh trượt luôn bị khoá khi không mô phỏng (_apply_slider_lock)"""
        if self.calib_keys is None and self.ratio_calib is None:
            self.on_brake_changed(robot_link().released)        # Trả lại trạng thái bật / tắt bình thường
            return
        for w in (list(self.sliders.values()) + list(self.line_edits.values()) + [b for b, _ in self.action_buttons]
                  + [self.jog_panel, self.txt_x, self.txt_y, self.txt_z, self.chk_linear, self.btn_basic, self.btn_step]):
            w.setEnabled(False)
        keys = self.calib_keys if self.calib_keys is not None else {2}
        for i, (b_minus, b_plus) in self.joint_btn_map.items():
            for b in (b_minus, b_plus):
                b.setEnabled(i in keys)
        if self.ratio_calib is not None:
            for w in [self.sliders[2], self.line_edits[2], self.btn_basic, self.btn_step] + \
                     [b for b, key in self.action_buttons if key == "move.btn_auto"]:
                w.setEnabled(True)
        self._apply_slider_lock()

    def _show_zero_calib_text(self, actual=None):
        if self.calib_keys is None:
            return
        names = ", ".join(joint_label(k) for k in sorted(self.calib_keys))
        self.lbl_teach.setText(tr("move.zero_title", joints=names))
        hint = tr("move.zero_hint")
        if actual:
            values = ", ".join(f"{joint_label(k)} = {actual[k]:.2f}" for k in sorted(self.calib_keys) if k in actual)
            hint += "\n" + tr("move.zero_actual", values=values)
        self.lbl_teach_hint.setText(hint)

    def on_link_feedback_calib(self, q):
        """Vị trí encoder (theo mốc cũ) của khớp đang hiệu chỉnh -> hiện ở thanh OK / CANCEL"""
        if self.calib_keys is not None:
            self._show_zero_calib_text(q)
        if self.ratio_calib is not None:
            self._show_ratio_calib_text(q)

    # =========================================================
    # HIỆU CHỈNH TỈ SỐ TRUYỀN RAY GX (mở từ trang Setting, robot thật đang chạy)
    #   Điểm đầu = vị trí encoder của ray lúc bắt đầu. Người dùng cho ray chạy một quãng bằng điều khiển của GX
    #   (◄ ►, thanh trượt, Auto, Step), đo quãng thật bằng thước, nhập vào ô ở thanh OK / CANCEL rồi bấm OK;
    #   cửa sổ chính tính tỉ số mới = tỉ số cũ × quãng thật / quãng phần mềm đo (theo encoder)
    # =========================================================
    def begin_ratio_calib(self, start_mm, mm_per_rev):
        self.stop_motion()
        self.ratio_calib = {"start": float(start_mm), "ratio": float(mm_per_rev), "error": None}
        self.teach_active = True
        pose = robot_link().robot_pose()
        if pose:
            self.set_external_joints(pose)
        self.spn_ratio_measured.setValue(0.0)
        self.ratio_row.show()
        self._apply_calib_controls()
        self._show_ratio_calib_text()
        self.teach_bar.show()
        self.teach_bar.raise_()

    def end_ratio_calib(self):
        if self.ratio_calib is None:
            return
        self.ratio_calib = None
        self.stop_motion()
        self.teach_active = False
        self.ratio_row.hide()
        self.teach_bar.hide()
        self._apply_calib_controls()

    def ratio_calib_values(self):
        """(quãng ray phần mềm đo theo encoder từ điểm đầu (mm), quãng đo thật người dùng nhập (mm), ray còn đang chạy)"""
        link = robot_link()
        fb, target = link.last_feedback, link.robot_pose()
        cur = fb[2] if fb else self.ratio_calib["start"]
        moving = bool(self.targets or self._linear is not None or self._step_timer.isActive()) or \
            (target is not None and abs(target[2] - cur) > 0.1)
        return abs(cur - self.ratio_calib["start"]), self.spn_ratio_measured.value(), moving

    def show_ratio_calib_error(self, text):
        if self.ratio_calib is not None:
            self.ratio_calib["error"] = text
            self._show_ratio_calib_text()

    def _show_ratio_calib_text(self, actual=None):
        rc = self.ratio_calib
        if rc is None:
            return
        self.lbl_teach.setText(tr("move.ratio_title", ratio=rc["ratio"]))
        fb = actual or robot_link().last_feedback
        lines = [tr("move.ratio_hint", min=RAIL_CALIB_MIN_MM)]
        if fb and 2 in fb:
            lines.append(tr("move.ratio_shown", d=abs(fb[2] - rc["start"]), a=rc["start"], b=fb[2]))
        if rc["error"]:
            lines.append("⚠ " + rc["error"])
        self.lbl_teach_hint.setText("\n".join(lines))

    def toggle_toolbar_frames(self):
        joint_frames, tcp = self.btn_tb_base.isChecked(), self.btn_tb_tcp.isChecked()
        if joint_frames != self.show_joint_frames:
            self.log.info(tr("log.move.frames_joint", state=tr("common.on") if joint_frames else tr("common.off")))
        if tcp != self.show_tcp:
            self.log.info(tr("log.move.frames_tcp", state=tr("common.on") if tcp else tr("common.off")))
        self.show_joint_frames, self.show_tcp = joint_frames, tcp
        self.update_robot_posture()

    def update_frames_visibility(self):
        """Chỉ bật/tắt hiển thị hệ trục khi trạng thái nút thay đổi"""
        state = (self.show_joint_frames, self.show_tcp)
        if state == self._frames_visible: return
        self._frames_visible = state
        for frames in self.joint_axes.values():
            for act in frames.values(): act.SetVisibility(self.show_joint_frames)
        for act in self.tcp_axes.values(): act.SetVisibility(self.show_tcp)

    def update_robot_posture(self):
        # Kiểm tra va chạm trước khi áp dụng tư thế mới: va chạm (hoặc đang khóa) -> giữ tư thế an toàn cuối
        if not self._external_pose and self.joint_values != self._safe_q \
                and not collision_guard().allow(self.joint_values):
            self._clear_targets()
            self._cancel_step()
            self.apply_joint_values(dict(self._safe_q))
        self._safe_q = dict(self.joint_values)
        matrices = self.kinematics.link_matrices(self.joint_values)
        for i, M in matrices.items():
            if i in self.actors:
                self.actors[i].user_matrix = M

        # Chỉ cập nhật ma trận cho các hệ trục đang hiển thị (hệ trục khâu đế cố định, giữ ma trận đơn vị)
        if self.show_joint_frames:
            for i, M in matrices.items():
                for act in self.joint_axes[i].values(): act.user_matrix = M

        M_tcp = self.kinematics.tcp_pose(self.joint_values)        # T_base·A1…A7·T_tool (bảng DH)
        if self.show_tcp:
            for act in self.tcp_axes.values(): act.user_matrix = M_tcp

        self.update_frames_visibility()

        self.tcp_pos = M_tcp[:3, 3]
        x, y, z = self.tcp_pos
        self.txt_x.setText(f"{x:.2f}")
        self.txt_y.setText(f"{y:.2f}")
        self.txt_z.setText(f"{z:.2f}")

        # Chế độ robot thật: trang đang hiển thị gửi tư thế mới xuống robot (trang ẩn không điều khiển robot)
        if self.isVisible():
            robot_link().command(self.joint_values)
        self.request_render()

    # =========================================================
    # THẢ ĐỘNG CƠ (KÉO TAY) – chỉ khi đang chạy robot thật
    # =========================================================
    def _brake_selection(self):
        return {i for i, chk in self.brake_checks.items() if chk.isChecked()}

    def toggle_brake(self):
        link = robot_link()
        if link.released:
            link.set_brake_release(set())
            return
        keys = self._brake_selection()
        if not keys:
            self._show_brake_status(tr("move.brake_none"), "error")
            return
        joints = ", ".join(joint_label(i) for i in sorted(keys))
        box = QMessageBox(QMessageBox.Warning, tr("move.dlg_brake_title"), tr("move.dlg_brake_text", joints=joints),
                          parent=self)
        yes = box.addButton(tr("common.yes"), QMessageBox.YesRole)
        box.addButton(tr("common.no"), QMessageBox.NoRole)
        box.exec_()
        if box.clickedButton() is not yes:
            return
        self.stop_motion()
        if not link.set_brake_release(keys):
            self._show_brake_status(tr("move.brake_failed"), "error")

    def on_brake_selection(self, *_):
        """Đổi khớp được chọn trong lúc đang mở phanh -> áp dụng ngay (bỏ chọn hết = đóng phanh)"""
        link = robot_link()
        if link.released:
            link.set_brake_release(self._brake_selection())

    def _show_brake_status(self, text, state):
        self.lbl_brake_status.setText(text)
        set_state(self.lbl_brake_status, state)
        self.lbl_brake_status.setVisible(bool(text))

    def on_brake_changed(self, released):
        """Thả động cơ: nút đổi thành "Giữ động cơ" (màu cảnh báo), khớp đang thả tô cam, khoá các nút điều khiển
        (robot đang được kéo tay); giữ động cơ: trở lại như cũ"""
        released = set(released)
        self.btn_brake.setText(tr("move.btn_brake_close") if released else tr("move.btn_brake_open"))
        active = "true" if released else "false"
        if self.btn_brake.property("active") != active:
            self.btn_brake.setProperty("active", active)
            repolish(self.btn_brake)
        for i, chip in self.brake_checks.items():
            state = "free" if i in released else ""
            if (chip.property("state") or "") != state:
                chip.setProperty("state", state)
                repolish(chip)
        controls = (list(self.sliders.values()) + list(self.line_edits.values()) + self.joint_buttons
                    + [b for b, _ in self.action_buttons]
                    + [self.jog_panel, self.txt_x, self.txt_y, self.txt_z, self.chk_linear, self.btn_basic, self.btn_step])
        for w in controls:
            w.setEnabled(not released)
        self._show_brake_status("", "ok")
        if self.calib_keys is not None or getattr(self, "ratio_calib", None) is not None:
            self._apply_calib_controls()
        self._apply_slider_lock()

    def _apply_slider_lock(self):
        """Thanh trượt khớp chỉ dùng khi MÔ PHỎNG: đang kết nối / chạy robot thật -> khoá (vẫn hiện vị trí robot).
        Robot thật: dùng ◄ ► hoặc ô giá trị + Auto (chạy theo % tốc độ, có tăng / giảm tốc)"""
        sim = robot_link().state == "sim"
        tip = "" if sim else tr("move.tip_slider_real")
        for slider in self.sliders.values():
            if not sim:
                slider.setEnabled(False)
            if slider.toolTip() != tip:
                slider.setToolTip(tip)

    def on_link_state_brake(self, state):
        self.brake_card.setVisible(state == "real")

    def hideEvent(self, event):
        # Rời trang Move giữa lúc đang chạy 1 bước (Step Mode) -> dừng bước đó, không chạy tiếp khi trang đã ẩn
        self._cancel_step()
        robot_link().set_brake_release(set())      # Rời trang Move -> giữ động cơ (bật lực) ngay tại chỗ
        super().hideEvent(event)
