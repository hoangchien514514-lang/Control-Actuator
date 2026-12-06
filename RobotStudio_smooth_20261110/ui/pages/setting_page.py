import time
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QFrame, QLabel, QPushButton,
                             QComboBox, QButtonGroup, QColorDialog, QDoubleSpinBox, QScrollArea, QSizePolicy,
                             QMessageBox, QStackedWidget)
from PyQt5.QtWidgets import QCheckBox
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor
from core.app_logger import get_logger
from kinematics.control_robot import JOINT_IDS, get_kinematics
from kinematics.joint_limits import joint_limits, RAIL, MIN_RAIL_SPAN, RAIL_IK_MODES
from core.user_settings import (load_home_point, save_home_point, load_serial_settings, save_serial_settings,
                                 load_last_joints, load_setting_tab, save_setting_tab, load_auto_connect,
                                 save_auto_connect)
from core.i18n import tr, language_manager, joint_name
from core.theme import theme_manager, set_role, set_state, repolish, color, PRESET_ACCENTS
from core.view_style import view_style, BACKGROUND_MODES, DEFAULT_LINK_COLORS
from hardware.robot_link import robot_link, available_ports, BAUD_RATES, DEFAULT_BAUD, EncoderReader
from hardware.motor_config import (load_motor_config, MotorConfigError, RAIL_RATIO_RANGE, RAIL_CALIB_MIN_MM,
                                   CONTROL_MODES, CONTROL_MODE_TEXT, CONTROL_MODE_HINT, MIT_KP_RANGE, MIT_KD_RANGE,
                                   save_direction, save_encoder_positive, rotation_sense, ENCODER_POSITIVE,
                                   DEFAULT_ENCODER_POSITIVE, RELEASE_HOLD_RANGE, RELEASE_HOLD_JOINTS)
from kinematics.collision import collision_guard, MARGIN_RANGE

# ==========================================
# TRANG CÀI ĐẶT
#   - Ngôn ngữ: chọn trong danh sách file assets/lang/*.json, áp dụng ngay cho mọi trang
#   - Giao diện: chế độ Sáng / Tối (mỗi file assets/themes/*.json là 1 lựa chọn) + màu chủ đạo tuỳ chọn / ngẫu nhiên
#   - Khung 3D: màu từng khâu của mô hình, nền khung 3D theo giao diện / một màu / chuyển màu (core/view_style.py),
#     áp dụng ngay cho khung 3D ở Home, Move, Program
#   - Kết nối robot thật: chọn cổng COM + baud của bộ chuyển USB-CAN rồi bấm "Kết nối" (7 động cơ RobStride
#     điều khiển trực tiếp bằng Python, xem robot_link.py); chưa kết nối = mô phỏng. Chọn chế độ điều khiển động cơ
#     CSP / PP / MIT (kp, kd) – lưu vào config/motor_config.json, áp dụng ở lần kết nối sau
#     Lực giữ khi thả động cơ đặt riêng từng khớp J1..J6 (motion.release_hold_pct), áp dụng ngay
#   - Hiệu chỉnh góc 0: đọc encoder 7 động cơ KHÔNG cấp lực (xoay tay được), mô hình 3D chạy theo robot thật;
#     robot ở tư thế 0 -> lưu góc encoder làm mốc 0 (zero_deg trong config/motor_config.json)
#   - Giới hạn trục ngoài: thu hẹp hành trình ray GX trong hành trình vật lý (joint_limits.py);
#     chọn cách ray tham gia khi giải động học ngược (tự do / ưu tiên tay máy / khoá ray, quãng tối đa)
#   - An toàn – chống va chạm: bật/tắt kiểm tra va chạm, khoảng cách an toàn (collision.py)
#   - Điểm Home: giá trị 7 khớp mà nút Home ở trang Move chạy về
#     (nhập tay, hoặc "Cập nhật điểm Home" -> sang trang Move di chuyển robot rồi bấm OK, giống cập nhật điểm)
#   - Các thẻ chia vào 5 tab nhỏ (Chung, Robot thật, Hiệu chỉnh, Chuyển động, An toàn) – thanh tab kiểu nút gạt như
#     Basic / Step Mode ở trang Move; mỗi tab là một vùng cuộn (cửa sổ nhỏ không bị tràn); nhớ tab đang mở
#   - Mọi lựa chọn được lưu tự động (QSettings), lần mở sau tự áp dụng lại
# ==========================================

LOG_DELAY_MS = 800      # Sửa liên tục (bấm giữ mũi tên ô số) -> chỉ ghi log giá trị cuối
HOME_COLUMNS = 4        # Số ô khớp mỗi hàng ở thẻ Điểm Home
HOLD_COLUMNS = 6        # Số ô khớp mỗi hàng ở mục Lực giữ khi thả động cơ (J1..J6 trên 1 hàng)
# Cột "Đang quay" khi đọc encoder không cấp lực: encoder đổi ít nhất chừng này giữa 2 lần đọc (5 lần/giây) mới tính là
# đang quay; hiện chiều quay thêm chừng này giây sau lần quay cuối
TURN_MIN_DEG = 0.3
TURN_SHOW_S = 1.0
DIRECTION_TEXT = {1: "settings.dir_cw", 0: "settings.dir_ccw"}     # Ô Chiều quay: direction = 1 / 0
TURN_TEXT = {"cw": "settings.turn_cw", "ccw": "settings.turn_ccw"}  # Cột Đang quay
ENC_POS_TEXT = {"ccw": "settings.enc_pos_ccw", "cw": "settings.enc_pos_cw"}   # Ô Encoder tăng khi trục quay
# Bảng giám sát động cơ khi chạy robot thật: (khoá tiêu đề cột)
MONITOR_COLUMNS = ("settings.mon_joint", "settings.mon_pos", "settings.mon_err", "settings.mon_vel",
                   "settings.mon_torque", "settings.mon_temp")
MONITOR_WARN = 0.7      # Đạt 70 % ngưỡng an toàn -> tô vàng; vượt ngưỡng -> tô đỏ
# Các tab nhỏ: (khoá tên tab, khoá chú thích) theo thứ tự hiển thị
SETTING_TABS = (("settings.tab_general", "settings.tip_tab_general"), ("settings.tab_robot", "settings.tip_tab_robot"),
                ("settings.tab_calib", "settings.tip_tab_calib"), ("settings.tab_motion", "settings.tip_tab_motion"),
                ("settings.tab_safety", "settings.tip_tab_safety"))
RAIL_IK_TEXT = {"free": "settings.rail_ik_free", "arm_first": "settings.rail_ik_arm_first",
                "locked": "settings.rail_ik_locked"}     # Chữ hiển thị của từng chế độ ray khi giải động học ngược
VIEW_BG_TEXT = {"theme": "settings.view_bg_theme", "solid": "settings.view_bg_solid",
                "gradient": "settings.view_bg_gradient"}  # Chữ hiển thị của từng kiểu nền khung 3D
VIEW_LINK_COLUMNS = 4   # Số ô màu khâu mỗi hàng ở thẻ Khung 3D

def confirm(parent, title, text):
    """Hộp hỏi Có / Không với chữ nút theo ngôn ngữ đang chọn"""
    box = QMessageBox(QMessageBox.Question, title, text, parent=parent)
    yes = box.addButton(tr("common.yes"), QMessageBox.YesRole)
    box.addButton(tr("common.no"), QMessageBox.NoRole)
    box.exec_()
    return box.clickedButton() is yes

def _expanding(widget):
    """Ô nhập co giãn theo chiều ngang thay vì cố định kích thước"""
    widget.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
    widget.setMinimumWidth(60)
    return widget

class _FocusWheelCombo(QComboBox):
    """Ô chọn chỉ đổi giá trị bằng lăn chuột khi đã được bấm chọn (có focus): lăn chuột để cuộn trang Setting mà con
    trỏ đi ngang qua ô không làm đổi giá trị (dùng cho chế độ động cơ – thiết lập ảnh hưởng an toàn)"""
    def __init__(self, *args):
        super().__init__(*args)
        self.setFocusPolicy(Qt.StrongFocus)

    def wheelEvent(self, event):
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()                  # Chuyển cho vùng cuộn của trang

class _FocusWheelSpin(QDoubleSpinBox):
    """Ô số chỉ đổi bằng lăn chuột khi đã được bấm chọn (như _FocusWheelCombo)"""
    def __init__(self, *args):
        super().__init__(*args)
        self.setFocusPolicy(Qt.StrongFocus)

    def wheelEvent(self, event):
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()

def _make_spin(lo, hi, value, cls=QDoubleSpinBox):
    spin = _expanding(set_role(cls(), "stepSpin"))
    spin.setRange(lo, hi)
    spin.setDecimals(2)
    spin.setSingleStep(1.0)
    spin.setValue(min(hi, max(lo, value)))
    spin.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
    return spin

class SettingPage(QWidget):
    teach_home_requested = pyqtSignal()     # Cửa sổ chính chuyển sang trang Move ở chế độ cập nhật điểm Home
    rail_ratio_calib_requested = pyqtSignal()   # Cửa sổ chính chuyển sang trang Move để đo tỉ số truyền ray
    calib_pose = pyqtSignal(dict)           # Tư thế đọc từ encoder lúc hiệu chỉnh -> mô hình 3D các trang chạy theo
    zero_calib_requested = pyqtSignal(list) # Cửa sổ chính chuyển sang trang Move để hiệu chỉnh mốc 0 các khớp này

    def __init__(self):
        super().__init__()
        self.log = get_logger("Setting")
        self.lang = language_manager()
        self.theme = theme_manager()
        self.limits = joint_limits()
        self._motor_config_path = None      # None = config/motor_config.json của phần mềm (bài kiểm tra có thể đổi)
        set_role(self, "page")
        self.setAttribute(Qt.WA_StyledBackground, True)

        # Tiêu đề + thanh tab nhỏ (kiểu nút gạt như Basic / Step Mode ở trang Move) + nội dung từng tab
        outer = QVBoxLayout(self)
        outer.setContentsMargins(20, 16, 20, 10)
        outer.setSpacing(10)
        self.lbl_title = set_role(QLabel(), "pageTitle")
        outer.addWidget(self.lbl_title)
        tab_bar = set_role(QFrame(), "modeBar")
        tab_layout = QHBoxLayout(tab_bar)
        tab_layout.setContentsMargins(3, 3, 3, 3)
        tab_layout.setSpacing(0)
        self.tab_buttons = []
        for n, _ in enumerate(SETTING_TABS):
            btn = set_role(QPushButton(), "modeTab")
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(lambda _, k=n: self.show_tab(k))
            tab_layout.addWidget(btn)
            self.tab_buttons.append(btn)
        outer.addWidget(tab_bar)
        self.tabs = QStackedWidget()
        outer.addWidget(self.tabs, stretch=1)

        # Mỗi tab: các hàng thẻ; hàng có nhiều thẻ chia theo tỉ lệ (thẻ, độ giãn); None = khoảng trống
        # (thẻ thứ tự dựng: thẻ Kết nối tạo robot_link trước các thẻ Hiệu chỉnh / Tỉ số truyền dùng tới)
        language, theme, view3d = self._build_language_card(), self._build_theme_card(), self._build_view3d_card()
        connect, motor_mode = self._build_connect_card(), self._build_motor_mode_card()
        calib, ratio = self._build_calib_card(), self._build_ratio_card()
        rail, home = self._build_rail_card(), self._build_home_card()
        safety = self._build_safety_card()
        for rows in ([[(language, 1), (theme, 2)], [(view3d, 1)]], # Chung
                     [[(connect, 1)], [(motor_mode, 1)]],          # Robot thật
                     [[(calib, 1)], [(ratio, 1), (None, 1)]],      # Hiệu chỉnh
                     [[(rail, 1), (home, 2)]],                     # Chuyển động
                     [[(safety, 1), (None, 1)]]):                  # An toàn
            self.tabs.addWidget(self._tab_page(rows))
        self.lbl_saved = set_role(QLabel(), "hint")
        self.lbl_saved.setWordWrap(True)
        outer.addWidget(self.lbl_saved)
        self.show_tab(load_setting_tab(len(SETTING_TABS)))

        self.lang.language_changed.connect(self.retranslate_ui)
        self.theme.theme_changed.connect(self.refresh_theme_controls)
        self.theme.theme_changed.connect(self.refresh_view3d_controls)
        self.view.changed.connect(self.refresh_view3d_controls)
        self.limits.changed.connect(self.on_limits_changed)
        self.retranslate_ui()
        self.refresh_theme_controls()

    # =========================================================
    # DỰNG GIAO DIỆN
    # =========================================================
    @staticmethod
    def _card():
        card = set_role(QFrame(), "card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(16, 12, 16, 16)
        lay.setSpacing(10)
        title = set_role(QLabel(), "cardTitle")
        lay.addWidget(title)
        return card, lay, title

    @staticmethod
    def _tab_page(rows):
        """Nội dung 1 tab trong vùng cuộn: cửa sổ nhỏ hơn nội dung thì cuộn, không ép cả ứng dụng giãn ra"""
        scroll = set_role(QScrollArea(), "bare")
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        set_role(scroll.viewport(), "transparent")
        content = set_role(QWidget(), "transparent")
        lay = QVBoxLayout(content)
        lay.setContentsMargins(0, 4, 0, 4)
        lay.setSpacing(14)
        for row in rows:
            line = QHBoxLayout()
            line.setSpacing(14)
            for widget, stretch in row:
                if widget is None:
                    line.addStretch(stretch)
                else:
                    line.addWidget(widget, stretch=stretch, alignment=Qt.AlignTop)
            lay.addLayout(line)
        lay.addStretch()
        scroll.setWidget(content)
        return scroll

    def show_tab(self, index):
        """Mở tab nhỏ thứ index (nhớ lại cho lần mở sau)"""
        index = min(max(int(index), 0), len(SETTING_TABS) - 1)
        self.tabs.setCurrentIndex(index)
        for k, btn in enumerate(self.tab_buttons):
            btn.setProperty("active", k == index)
            repolish(btn)
        save_setting_tab(index)

    @staticmethod
    def _hint():
        lbl = set_role(QLabel(), "hint")
        lbl.setWordWrap(True)
        return lbl

    def _build_language_card(self):
        card, lay, self.lbl_lang_title = self._card()
        self.cmb_language = _expanding(QComboBox())
        self.cmb_language.activated.connect(self.on_language_selected)
        lay.addWidget(self.cmb_language)
        self.lbl_lang_hint = self._hint()
        lay.addWidget(self.lbl_lang_hint)
        lay.addStretch()
        return card

    def _build_theme_card(self):
        card, lay, self.lbl_theme_title = self._card()
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(12)

        # Chế độ: mỗi file assets/themes/*.json là 1 nút (Sáng / Tối / theme thêm sau)
        self.lbl_mode = QLabel()
        grid.addWidget(self.lbl_mode, 0, 0, Qt.AlignLeft | Qt.AlignVCenter)
        mode_row = QHBoxLayout()
        mode_row.setSpacing(8)
        self.mode_group = QButtonGroup(self)
        self.mode_buttons = {}
        for theme_id, meta in self.theme.available_themes():
            btn = set_role(QPushButton(), "segment")
            btn.setCheckable(True)
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(lambda _, t=theme_id: self.on_theme_selected(t))
            self.mode_group.addButton(btn)
            self.mode_buttons[theme_id] = (btn, meta)
            mode_row.addWidget(btn)
        mode_row.addStretch()
        grid.addLayout(mode_row, 0, 1)

        # Màu chủ đạo: ô màu hiện tại + màu gợi ý + chọn tuỳ ý / ngẫu nhiên / mặc định
        self.lbl_accent = QLabel()
        grid.addWidget(self.lbl_accent, 1, 0, Qt.AlignLeft | Qt.AlignVCenter)
        accent_row = QHBoxLayout()
        accent_row.setSpacing(8)
        self.swatch_current = set_role(QPushButton(), "swatch")
        self.swatch_current.setFixedSize(40, 40)
        self.swatch_current.setCursor(Qt.PointingHandCursor)
        self.swatch_current.clicked.connect(self.pick_accent)
        accent_row.addWidget(self.swatch_current)
        self.lbl_accent_hex = set_role(QLabel(), "muted")
        accent_row.addWidget(self.lbl_accent_hex)
        self.preset_buttons = []
        for preset in PRESET_ACCENTS:
            sw = set_role(QPushButton(), "swatch")
            sw.setFixedSize(28, 28)
            sw.setCursor(Qt.PointingHandCursor)
            sw.clicked.connect(lambda _, c=preset: self.on_accent_selected(c))
            accent_row.addWidget(sw)
            self.preset_buttons.append((sw, preset))
        accent_row.addStretch()
        grid.addLayout(accent_row, 1, 1)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)
        self.btn_pick = set_role(QPushButton(), "accentOutlineSm")
        self.btn_random = set_role(QPushButton(), "accentOutlineSm")
        self.btn_default = set_role(QPushButton(), "accentOutlineSm")
        for btn, slot in ((self.btn_pick, self.pick_accent), (self.btn_random, self.random_accent),
                          (self.btn_default, self.reset_accent)):
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(slot)
            btn_row.addWidget(btn)
        btn_row.addStretch()
        grid.addLayout(btn_row, 2, 1)
        grid.setColumnStretch(1, 1)
        lay.addLayout(grid)
        self.lbl_theme_hint = self._hint()
        lay.addWidget(self.lbl_theme_hint)
        lay.addStretch()
        return card

    @staticmethod
    def _color_swatch(slot):
        """Ô màu tròn nhỏ: bấm để chọn màu"""
        sw = set_role(QPushButton(), "swatch")
        sw.setFixedSize(28, 28)
        sw.setCursor(Qt.PointingHandCursor)
        sw.clicked.connect(slot)
        return sw

    def _build_view3d_card(self):
        """Khung 3D: nền (theo giao diện / một màu / chuyển màu) và màu từng khâu của mô hình"""
        card, lay, self.lbl_view3d_title = self._card()
        self.view = view_style()
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(12)

        # Nền: ô chọn kiểu nền + ô màu (một màu: 1 ô; chuyển màu: màu trên, màu dưới; theo giao diện: ẩn)
        self.lbl_view_bg = QLabel()
        grid.addWidget(self.lbl_view_bg, 0, 0, Qt.AlignLeft | Qt.AlignVCenter)
        bg_row = QHBoxLayout()
        bg_row.setSpacing(8)
        self.cmb_view_bg = _FocusWheelCombo()
        for mode in BACKGROUND_MODES:
            self.cmb_view_bg.addItem("", mode)
        self.cmb_view_bg.activated.connect(self.on_view_bg_mode)
        bg_row.addWidget(self.cmb_view_bg)
        self.view_bg_swatches = {}
        for which in ("top", "bottom"):
            lbl = set_role(QLabel(), "muted")
            sw = self._color_swatch(lambda _, k=which: self.pick_view_bg(k))
            bg_row.addSpacing(6)
            bg_row.addWidget(lbl)
            bg_row.addWidget(sw)
            self.view_bg_swatches[which] = (sw, lbl)
        bg_row.addStretch()
        grid.addLayout(bg_row, 0, 1)

        # Màu từng khâu: ray (đế), bàn trượt GX, khâu J1 … J6
        self.lbl_view_links = QLabel()
        grid.addWidget(self.lbl_view_links, 1, 0, Qt.AlignLeft | Qt.AlignTop)
        links = QGridLayout()
        links.setHorizontalSpacing(18)
        links.setVerticalSpacing(8)
        self.view_link_swatches = {}
        for n, i in enumerate(sorted(DEFAULT_LINK_COLORS)):
            cell = QHBoxLayout()
            cell.setSpacing(8)
            sw = self._color_swatch(lambda _, k=i: self.pick_view_link(k))
            lbl = QLabel()
            cell.addWidget(sw)
            cell.addWidget(lbl)
            cell.addStretch()
            links.addLayout(cell, n // VIEW_LINK_COLUMNS, n % VIEW_LINK_COLUMNS)
            self.view_link_swatches[i] = (sw, lbl)
        grid.addLayout(links, 1, 1)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)
        self.btn_view_links_default = set_role(QPushButton(), "accentOutlineSm")
        self.btn_view_bg_default = set_role(QPushButton(), "accentOutlineSm")
        for btn, slot in ((self.btn_view_links_default, self.reset_view_links),
                          (self.btn_view_bg_default, self.reset_view_bg)):
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(slot)
            btn_row.addWidget(btn)
        btn_row.addStretch()
        grid.addLayout(btn_row, 2, 1)
        grid.setColumnStretch(1, 1)
        lay.addLayout(grid)
        self.lbl_view3d_hint = self._hint()
        lay.addWidget(self.lbl_view3d_hint)
        return card

    def _build_connect_card(self):
        """Kết nối robot thật: chọn cổng COM + baud của bộ chuyển USB-CAN rồi bấm Kết nối"""
        card, lay, self.lbl_run_title = self._card()
        self.link = robot_link()
        self._run_status = ("settings.status_sim", {}, "info")

        row = QHBoxLayout()
        row.setSpacing(8)
        self.lbl_port = QLabel()
        self.cmb_port = _expanding(QComboBox())
        self.cmb_port.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cmb_port.setMinimumContentsLength(8)
        self.btn_refresh_ports = set_role(QPushButton(), "accentOutlineSm")
        self.btn_refresh_ports.setCursor(Qt.PointingHandCursor)
        self.btn_refresh_ports.clicked.connect(self.refresh_ports)
        self.lbl_baud = QLabel()
        self.cmb_baud = QComboBox()
        for b in BAUD_RATES:
            self.cmb_baud.addItem(str(b), b)
        self.btn_connect = set_role(QPushButton(), "accentFill")
        self.btn_connect.setCursor(Qt.PointingHandCursor)
        self.btn_connect.clicked.connect(self.on_connect_clicked)
        row.addWidget(self.lbl_port)
        row.addWidget(self.cmb_port, stretch=3)
        row.addWidget(self.btn_refresh_ports)
        row.addSpacing(8)
        row.addWidget(self.lbl_baud)
        row.addWidget(self.cmb_baud, stretch=1)
        row.addSpacing(8)
        row.addWidget(self.btn_connect)
        lay.addLayout(row)
        # Tự kết nối khi mở phần mềm (cổng COM, baud đang chọn) – mặc định tắt: luôn mở ở mô phỏng
        self.chk_auto_connect = QCheckBox()
        self.chk_auto_connect.setChecked(load_auto_connect())
        self.chk_auto_connect.toggled.connect(self.on_auto_connect_toggled)
        lay.addWidget(self.chk_auto_connect)

        self.lbl_run_status = set_role(QLabel(), "statusBold")
        self.lbl_run_status.setWordWrap(True)
        lay.addWidget(self.lbl_run_status)

        # Bảng giám sát 7 động cơ (chỉ hiện khi đang chạy robot thật): vị trí, lệch bám, tốc độ, mô-men, nhiệt độ
        self.monitor = set_role(QWidget(), "transparent")
        mon = QGridLayout(self.monitor)
        mon.setContentsMargins(0, 4, 0, 4)
        mon.setHorizontalSpacing(16)
        mon.setVerticalSpacing(3)
        self.monitor_headers = [set_role(QLabel(), "fieldLabel") for _ in MONITOR_COLUMNS]
        for c, lbl in enumerate(self.monitor_headers):
            mon.addWidget(lbl, 0, c)
        self.monitor_rows = {}
        for r, i in enumerate(JOINT_IDS, start=1):
            cells = [set_role(QLabel(), "jointLabel")] + [set_role(QLabel(), "status") for _ in MONITOR_COLUMNS[1:]]
            for c, lbl in enumerate(cells):
                mon.addWidget(lbl, r, c)
            self.monitor_rows[i] = cells
        for c in range(len(MONITOR_COLUMNS)):
            mon.setColumnStretch(c, 1)
        self.lbl_monitor_hint = self._hint()
        mon.addWidget(self.lbl_monitor_hint, len(JOINT_IDS) + 1, 0, 1, len(MONITOR_COLUMNS))
        self.monitor.hide()
        lay.addWidget(self.monitor)

        self.lbl_run_hint = self._hint()
        lay.addWidget(self.lbl_run_hint)

        saved_port, saved_baud = load_serial_settings(DEFAULT_BAUD)
        self._saved_port = saved_port
        i = self.cmb_baud.findData(saved_baud)          # Baud đã lưu; không có trong danh sách -> mặc định
        self.cmb_baud.setCurrentIndex(i if i >= 0 else self.cmb_baud.findData(DEFAULT_BAUD))
        self.refresh_ports()
        # Người dùng chọn cổng / baud -> lưu ngay (không cần bấm Kết nối); quét lại danh sách cổng không ghi đè
        self.cmb_port.activated.connect(self.on_serial_selected)
        self.cmb_baud.activated.connect(self.on_serial_selected)
        self.link.state_changed.connect(self.on_link_state)
        self.link.state_changed.connect(self._on_link_state_zero)
        self.link.lost.connect(self.on_link_lost)
        self.link.zero_saved.connect(self.on_zero_saved)
        self.link.calib_changed.connect(self._on_calib_changed)
        self.link.progress.connect(self.on_link_progress)
        self.link.telemetry.connect(self.on_telemetry)
        self.on_link_state(self.link.state)
        return card

    def _build_motor_mode_card(self):
        """Chế độ điều khiển và cặp Kp/Kd MIT riêng cho từng khớp – dùng ở lần kết nối robot thật sau"""
        # Chỉ đổi được khi đang mô phỏng (động cơ phải STOP mới đổi chế độ), lưu ngay vào
        # config/motor_config.json và áp dụng ở lần kết nối sau.
        card, lay, self.lbl_motor_mode = self._card()
        mode_row = QHBoxLayout()
        mode_row.setSpacing(8)
        self.cmb_motor_mode = _expanding(_FocusWheelCombo())
        for mode in CONTROL_MODES:
            self.cmb_motor_mode.addItem("", mode)
        mode_row.addWidget(self.cmb_motor_mode, stretch=1)
        lay.addLayout(mode_row)
        try:
            _, gain_motors = load_motor_config(path=self._motor_config_path)
            self._mit_gain_motor_ids = {key: motor.can_id for key, motor in gain_motors.items()}
        except (MotorConfigError, KeyError):
            self._mit_gain_motor_ids = {}
        self.mit_gain_panel = QWidget()
        gain_grid = QGridLayout(self.mit_gain_panel)
        gain_grid.setContentsMargins(0, 2, 0, 2)
        gain_grid.setHorizontalSpacing(10)
        gain_grid.setVerticalSpacing(3)
        self.lbl_mit_gain_joint = set_role(QLabel(), "fieldLabel")
        self.lbl_mit_gain_kp = set_role(QLabel(), "fieldLabel")
        self.lbl_mit_gain_kd = set_role(QLabel(), "fieldLabel")
        gain_grid.addWidget(self.lbl_mit_gain_joint, 0, 0)
        gain_grid.addWidget(self.lbl_mit_gain_kp, 0, 1)
        gain_grid.addWidget(self.lbl_mit_gain_kd, 0, 2)
        self.mit_gain_joint_labels, self.mit_kp_spins, self.mit_kd_spins = {}, {}, {}
        for row, key in enumerate(JOINT_IDS, start=1):
            name = set_role(QLabel(), "fieldLabel")
            kp_spin = _make_spin(*MIT_KP_RANGE, 80.0, cls=_FocusWheelSpin)
            kd_spin = _make_spin(*MIT_KD_RANGE, 2.0, cls=_FocusWheelSpin)
            kp_spin.setSingleStep(1.0)
            kd_spin.setSingleStep(0.1)
            kp_spin.editingFinished.connect(lambda k=key: self.on_motor_mode_changed(k))
            kd_spin.editingFinished.connect(lambda k=key: self.on_motor_mode_changed(k))
            gain_grid.addWidget(name, row, 0)
            gain_grid.addWidget(kp_spin, row, 1)
            gain_grid.addWidget(kd_spin, row, 2)
            self.mit_gain_joint_labels[key] = name
            self.mit_kp_spins[key], self.mit_kd_spins[key] = kp_spin, kd_spin
        lay.addWidget(self.mit_gain_panel)
        self.lbl_mit_gain_hint = self._hint()
        lay.addWidget(self.lbl_mit_gain_hint)
        self.lbl_motor_mode_status = set_role(QLabel(), "status")
        self.lbl_motor_mode_status.setWordWrap(True)
        self.lbl_motor_mode_status.hide()
        lay.addWidget(self.lbl_motor_mode_status)
        self.lbl_motor_mode_hint = self._hint()
        lay.addWidget(self.lbl_motor_mode_hint)
        # Mức thả động cơ (trang Move -> Thả động cơ): % mô-men tối đa khớp được thả vẫn giữ lại, đặt RIÊNG từng khớp
        # J1..J6 (ray GX luôn thả hoàn toàn); áp dụng ngay
        self.lbl_release_hold = QLabel()
        lay.addWidget(self.lbl_release_hold)
        hold_grid = QGridLayout()
        hold_grid.setHorizontalSpacing(10)
        hold_grid.setVerticalSpacing(4)
        self.release_hold_spins, self.release_hold_labels = {}, {}
        for n, k in enumerate(RELEASE_HOLD_JOINTS):
            r, c = divmod(n, HOLD_COLUMNS)
            lbl = set_role(QLabel(), "fieldLabel")
            spin = _make_spin(*RELEASE_HOLD_RANGE, 0.0, cls=_FocusWheelSpin)
            spin.setDecimals(0)
            spin.setSingleStep(5.0)
            spin.setSuffix(" %")
            spin.editingFinished.connect(lambda k=k: self.on_release_hold_changed(k))
            hold_grid.addWidget(lbl, 2 * r, c)
            hold_grid.addWidget(spin, 2 * r + 1, c)
            self.release_hold_spins[k], self.release_hold_labels[k] = spin, lbl
        lay.addLayout(hold_grid)
        self.lbl_release_hold_hint = self._hint()
        lay.addWidget(self.lbl_release_hold_hint)
        self._load_release_hold()
        self._load_motor_mode()
        self.cmb_motor_mode.currentIndexChanged.connect(self.on_motor_mode_selected)
        self.on_link_state(self.link.state)
        return card

    def _build_calib_card(self):
        """Hiệu chỉnh góc 0: đọc encoder không cấp lực, đặt mốc 0 cho từng khớp / cả 7 khớp"""
        card, lay, self.lbl_calib_title = self._card()
        self._reader = None                 # EncoderReader khi đang đọc
        self._calib_values = {}             # {khớp: góc encoder (°)} lần đọc gần nhất
        self._calib_motors = {}
        self._calib_prefer = {}
        self._calib_holding = None
        self._pending_zero = None           # Khớp chờ hiệu chỉnh mốc 0 sau khi kết nối xong
        self._calib_status = ("settings.calib_status_idle", {}, "info")

        top = QHBoxLayout()
        top.setSpacing(8)
        self.btn_calib_start = set_role(QPushButton(), "accentFill")
        self.btn_calib_all = set_role(QPushButton(), "accentOutlineSm")
        for btn, slot in ((self.btn_calib_start, self.on_calib_toggle),
                          (self.btn_calib_all, lambda: self.start_zero_calib(list(JOINT_IDS)))):
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(slot)
            top.addWidget(btn)
        top.addStretch()
        # Chiều làm encoder động cơ tăng (encoder_positive): đổi ô này chỉ đổi nhãn thuận / ngược của mọi khớp,
        # robot chạy y như cũ
        self.lbl_enc_pos = QLabel()
        self.cmb_enc_pos = _FocusWheelCombo()
        for value in ENCODER_POSITIVE:
            self.cmb_enc_pos.addItem("", value)
        self.cmb_enc_pos.activated.connect(self.on_encoder_positive_selected)
        top.addWidget(self.lbl_enc_pos)
        top.addWidget(self.cmb_enc_pos)
        lay.addLayout(top)

        table = QGridLayout()
        table.setHorizontalSpacing(16)
        table.setVerticalSpacing(4)
        # Cột: Khớp | CAN ID | Encoder | Giá trị khớp | Mốc 0 | Chiều quay (direction, bấm để đổi) | Đang quay | Đặt 0
        self.calib_headers = [set_role(QLabel(), "fieldLabel") for _ in range(7)]
        for c, lbl in enumerate(self.calib_headers):
            table.addWidget(lbl, 0, c)
        self.calib_rows = {}                # {khớp: (nhãn khớp, CAN ID, encoder, giá trị khớp, mốc 0, nút Đặt 0)}
        self.calib_dir_buttons = {}         # {khớp: nút Chiều quay}
        self.calib_turn_labels = {}         # {khớp: nhãn Đang quay}
        self._calib_last_enc = {}           # {khớp: góc encoder lần đọc trước} – tính chiều đang quay
        self._calib_turn = {}               # {khớp: ("cw" | "ccw", thời điểm)}
        for r, i in enumerate(JOINT_IDS, start=1):
            cells = [set_role(QLabel(), "jointLabel")] + [set_role(QLabel(), "muted") for _ in range(4)]
            for c, lbl in enumerate(cells):
                table.addWidget(lbl, r, c)
            btn_dir = set_role(QPushButton(), "accentOutlineSm")
            btn_dir.setCursor(Qt.PointingHandCursor)
            btn_dir.clicked.connect(lambda _, k=i: self.on_direction_clicked(k))
            table.addWidget(btn_dir, r, 5)
            self.calib_dir_buttons[i] = btn_dir
            self.calib_turn_labels[i] = set_role(QLabel(), "muted")
            table.addWidget(self.calib_turn_labels[i], r, 6)
            btn = set_role(QPushButton(), "accentOutlineSm")
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(lambda _, k=i: self.start_zero_calib([k]))
            table.addWidget(btn, r, 7)
            self.calib_rows[i] = (*cells, btn)
        for c in range(7):
            table.setColumnStretch(c, 1)
        lay.addLayout(table)

        self.lbl_calib_status = set_role(QLabel(), "status")
        self.lbl_calib_status.setWordWrap(True)
        lay.addWidget(self.lbl_calib_status)
        self.lbl_calib_hint = self._hint()
        lay.addWidget(self.lbl_calib_hint)
        self._load_calib_config()
        self._update_calib_buttons()
        return card

    def _build_safety_card(self):
        """An toàn – chống va chạm: bật / tắt kiểm tra, khoảng cách an toàn giữa các khâu và với sàn"""
        card, lay, self.lbl_safety_title = self._card()
        guard = collision_guard()
        self.chk_collision = QCheckBox()
        self.chk_collision.setChecked(guard.enabled)
        self.chk_collision.toggled.connect(self.on_collision_toggled)
        lay.addWidget(self.chk_collision)
        self.chk_floor = QCheckBox()
        self.chk_floor.setChecked(guard.floor_enabled)
        self.chk_floor.toggled.connect(guard.set_floor_enabled)
        lay.addWidget(self.chk_floor)
        self.lbl_margin = set_role(QLabel(), "fieldLabel")
        lay.addWidget(self.lbl_margin)
        self.spn_margin = _make_spin(*MARGIN_RANGE, guard.margin)
        self.spn_margin.setDecimals(1)
        self.spn_margin.valueChanged.connect(guard.set_margin)
        lay.addWidget(self.spn_margin)
        self.lbl_safety_status = set_role(QLabel(), "status")
        self.lbl_safety_status.setWordWrap(True)
        lay.addWidget(self.lbl_safety_status)
        self.lbl_safety_hint = self._hint()
        lay.addWidget(self.lbl_safety_hint)
        lay.addStretch()
        return card

    def on_collision_toggled(self, on):
        collision_guard().set_enabled(on)
        self.spn_margin.setEnabled(on)
        self.chk_floor.setEnabled(on)
        self.refresh_safety_status()

    def refresh_safety_status(self):
        on = collision_guard().enabled
        self.lbl_safety_status.setText(tr("settings.safety_on") if on else tr("settings.safety_off_warning"))
        set_state(self.lbl_safety_status, "ok" if on else "error")

    def _build_rail_card(self):
        """Giới hạn di chuyển của trục ngoài (ray GX): thu hẹp trong hành trình vật lý"""
        card, lay, self.lbl_rail_title = self._card()
        plo, phi = self.limits.physical[RAIL]
        lo, hi = self.limits.rail
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(4)
        self.lbl_rail_min, self.lbl_rail_max = set_role(QLabel(), "fieldLabel"), set_role(QLabel(), "fieldLabel")
        self.spn_rail_min, self.spn_rail_max = _make_spin(plo, phi, lo), _make_spin(plo, phi, hi)
        for spin in (self.spn_rail_min, self.spn_rail_max):
            spin.valueChanged.connect(self.on_rail_edited)
        grid.addWidget(self.lbl_rail_min, 0, 0)
        grid.addWidget(self.lbl_rail_max, 0, 1)
        grid.addWidget(self.spn_rail_min, 1, 0)
        grid.addWidget(self.spn_rail_max, 1, 1)
        lay.addLayout(grid)
        row = QHBoxLayout()
        self.btn_rail_full = set_role(QPushButton(), "accentOutlineSm")
        self.btn_rail_full.setCursor(Qt.PointingHandCursor)
        self.btn_rail_full.clicked.connect(self.rail_full_travel)
        row.addWidget(self.btn_rail_full)
        row.addStretch()
        lay.addLayout(row)
        self.lbl_rail_status = set_role(QLabel(), "status")
        self.lbl_rail_status.setWordWrap(True)
        self.lbl_rail_status.hide()
        lay.addWidget(self.lbl_rail_status)
        self.lbl_rail_hint = self._hint()
        lay.addWidget(self.lbl_rail_hint)
        # Cách ray tham gia khi giải động học ngược: tự do / ưu tiên tay máy / khoá ray + quãng tối đa mỗi lần giải
        self.lbl_rail_ik = set_role(QLabel(), "fieldLabel")
        lay.addWidget(self.lbl_rail_ik)
        self.cmb_rail_ik = _expanding(QComboBox())
        for mode in RAIL_IK_MODES:
            self.cmb_rail_ik.addItem("", mode)
        self.cmb_rail_ik.setCurrentIndex(RAIL_IK_MODES.index(self.limits.rail_mode))
        self.cmb_rail_ik.currentIndexChanged.connect(self.on_rail_ik_edited)
        lay.addWidget(self.cmb_rail_ik)
        travel_row = QHBoxLayout()
        travel_row.setSpacing(12)
        self.lbl_rail_travel = set_role(QLabel(), "fieldLabel")
        self.spn_rail_travel = _make_spin(0.0, phi - plo, self.limits.rail_max_travel)
        self.spn_rail_travel.valueChanged.connect(self.on_rail_ik_edited)
        travel_row.addWidget(self.lbl_rail_travel)
        travel_row.addWidget(self.spn_rail_travel)
        lay.addLayout(travel_row)
        self.lbl_rail_ik_hint = self._hint()
        lay.addWidget(self.lbl_rail_ik_hint)
        self._update_rail_travel_enabled()
        lay.addStretch()
        self._rail_log_timer = QTimer(self)
        self._rail_log_timer.setSingleShot(True)
        self._rail_log_timer.setInterval(LOG_DELAY_MS)
        self._rail_log_timer.timeout.connect(self.log_rail)
        self._rail_ik_log_timer = QTimer(self)
        self._rail_ik_log_timer.setSingleShot(True)
        self._rail_ik_log_timer.setInterval(LOG_DELAY_MS)
        self._rail_ik_log_timer.timeout.connect(self.log_rail_ik)
        return card

    def _build_ratio_card(self):
        """Tỉ số truyền ray: mm bàn trượt đi khi trục ra động cơ quay 1 vòng (mm_per_rev trong config/motor_config.json)
        – nhập tay, hoặc đo thực tế trên robot thật"""
        card, lay, self.lbl_ratio_title = self._card()
        self.lbl_ratio = set_role(QLabel(), "fieldLabel")
        lay.addWidget(self.lbl_ratio)
        ratio_row = QHBoxLayout()
        ratio_row.setSpacing(8)
        self.spn_ratio = _make_spin(*RAIL_RATIO_RANGE, 100.0)
        self.spn_ratio.setDecimals(3)
        self.spn_ratio.setSingleStep(0.1)
        self.btn_ratio_save = set_role(QPushButton(), "accentOutlineSm")
        self.btn_ratio_calib = set_role(QPushButton(), "accentFill")
        for btn, slot in ((self.btn_ratio_save, self.on_ratio_save), (self.btn_ratio_calib, self.on_ratio_calib)):
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(slot)
        ratio_row.addWidget(self.spn_ratio, stretch=1)
        ratio_row.addWidget(self.btn_ratio_save)
        ratio_row.addWidget(self.btn_ratio_calib)
        lay.addLayout(ratio_row)
        self.lbl_ratio_status = set_role(QLabel(), "status")
        self.lbl_ratio_status.setWordWrap(True)
        lay.addWidget(self.lbl_ratio_status)
        self.lbl_ratio_hint = self._hint()
        lay.addWidget(self.lbl_ratio_hint)
        self._ratio_status = ("", {}, "info")
        self.link.rail_ratio_saved.connect(self.on_rail_ratio_saved)
        self._load_ratio_value()
        self._update_ratio_controls()
        lay.addStretch()
        return card

    def _build_home_card(self):
        card, lay, self.lbl_home_title = self._card()
        self._kinematics = get_kinematics()
        limits = self.limits.limits()
        home = load_home_point()

        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(4)
        self.home_spins = {}
        self.home_labels = {}
        for n, i in enumerate(JOINT_IDS):
            r, c = divmod(n, HOME_COLUMNS)
            lbl = set_role(QLabel(), "fieldLabel")
            spin = _make_spin(*limits[i], home[i])
            spin.valueChanged.connect(self.on_home_edited)
            grid.addWidget(lbl, 2 * r, c)
            grid.addWidget(spin, 2 * r + 1, c)
            self.home_spins[i], self.home_labels[i] = spin, lbl
        lay.addLayout(grid)

        row = QHBoxLayout()
        row.setSpacing(8)
        self.btn_home_teach = set_role(QPushButton(), "accentFill")
        self.btn_home_zero = set_role(QPushButton(), "accentOutlineSm")
        for btn, slot in ((self.btn_home_teach, self.teach_home_requested.emit), (self.btn_home_zero, self.home_zero)):
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(slot)
            row.addWidget(btn)
        row.addSpacing(12)
        self.lbl_home_tcp = set_role(QLabel(), "muted")
        self.lbl_home_tcp.setWordWrap(True)
        row.addWidget(self.lbl_home_tcp, stretch=1)
        lay.addLayout(row)
        self.lbl_home_hint = self._hint()
        lay.addWidget(self.lbl_home_hint)
        lay.addStretch()

        self._home_log_timer = QTimer(self)
        self._home_log_timer.setSingleShot(True)
        self._home_log_timer.setInterval(LOG_DELAY_MS)
        self._home_log_timer.timeout.connect(self.log_home)
        return card

    # =========================================================
    # NGÔN NGỮ & HIỂN THỊ
    # =========================================================
    def retranslate_ui(self, *_):
        self.lbl_title.setText(tr("settings.title"))
        for btn, (name_key, tip_key) in zip(self.tab_buttons, SETTING_TABS):
            btn.setText(tr(name_key))
            btn.setToolTip(tr(tip_key))
        self.lbl_lang_title.setText(tr("settings.language"))
        self.lbl_lang_hint.setText(tr("settings.language_hint"))
        self.lbl_theme_title.setText(tr("settings.theme"))
        self.lbl_mode.setText(tr("settings.mode"))
        self.lbl_accent.setText(tr("settings.accent"))
        self.btn_pick.setText(tr("settings.btn_pick"))
        self.btn_random.setText(tr("settings.btn_random"))
        self.btn_default.setText(tr("settings.btn_default"))
        self.swatch_current.setToolTip(tr("settings.btn_pick"))
        self.lbl_theme_hint.setText(tr("settings.theme_hint"))
        self.lbl_saved.setText(tr("settings.saved_hint"))
        for lbl, key in zip(self.monitor_headers, MONITOR_COLUMNS):
            lbl.setText(tr(key))
        for i, cells in self.monitor_rows.items():
            cells[0].setText(joint_name(i))
        self.lbl_monitor_hint.setText(tr("settings.mon_hint"))
        self.lbl_run_title.setText(tr("settings.run_title"))
        self.lbl_port.setText(tr("settings.port"))
        self.lbl_baud.setText(tr("settings.baud"))
        self.btn_refresh_ports.setText(tr("settings.btn_rescan"))
        self.btn_refresh_ports.setToolTip(tr("settings.tip_refresh_ports"))
        self.lbl_run_hint.setText(tr("settings.run_hint"))
        self.lbl_motor_mode.setText(tr("settings.motor_mode_label"))
        self.chk_auto_connect.setText(tr("settings.chk_auto_connect"))
        self.chk_auto_connect.setToolTip(tr("settings.tip_auto_connect"))
        self.lbl_release_hold.setText(tr("settings.release_hold_label"))
        for k, spin in self.release_hold_spins.items():
            self.release_hold_labels[k].setText(joint_name(k))
            spin.setToolTip(tr("settings.tip_release_hold", joint=joint_name(k)))
        self.lbl_release_hold_hint.setText(tr("settings.release_hold_hint"))
        for i in range(self.cmb_motor_mode.count()):
            self.cmb_motor_mode.setItemText(i, tr(CONTROL_MODE_TEXT[self.cmb_motor_mode.itemData(i)]))
        self.lbl_mit_gain_joint.setText(tr("settings.mit_gain_joint"))
        self.lbl_mit_gain_kp.setText(tr("settings.mit_kp"))
        self.lbl_mit_gain_kd.setText(tr("settings.mit_kd"))
        self.lbl_mit_gain_hint.setText(tr("settings.mit_gain_hint"))
        for key, name in self.mit_gain_joint_labels.items():
            can_id = self._mit_gain_motor_ids.get(key)
            name.setText(f"{joint_name(key)}" + (f" / ID{can_id}" if can_id is not None else ""))
        for spin in self.mit_kp_spins.values():
            spin.setToolTip(tr("settings.tip_mit_kp"))
        for spin in self.mit_kd_spins.values():
            spin.setToolTip(tr("settings.tip_mit_kd"))
        self._update_motor_mode_hint()
        self._show_run_status(*self._run_status)
        self.on_link_state(self.link.state)
        self.lbl_calib_title.setText(tr("settings.calib_title"))
        self.btn_calib_all.setText(tr("settings.btn_calib_all"))
        for lbl, key in zip(self.calib_headers, ("settings.calib_col_joint", "settings.calib_col_id",
                                                 "settings.calib_col_encoder", "settings.calib_col_value",
                                                 "settings.calib_col_zero", "settings.calib_col_dir",
                                                 "settings.calib_col_turn")):
            lbl.setText(tr(key))
        self.calib_headers[5].setToolTip(tr("settings.tip_calib_col_dir"))
        self.calib_headers[6].setToolTip(tr("settings.tip_calib_col_turn"))
        self.lbl_enc_pos.setText(tr("settings.enc_pos_label"))
        for i in range(self.cmb_enc_pos.count()):
            self.cmb_enc_pos.setItemText(i, tr(ENC_POS_TEXT[self.cmb_enc_pos.itemData(i)]))
        self.cmb_enc_pos.setToolTip(tr("settings.tip_enc_pos"))
        self.lbl_enc_pos.setToolTip(tr("settings.tip_enc_pos"))
        for row in self.calib_rows.values():
            row[5].setText(tr("settings.btn_calib_one"))
        self.lbl_calib_hint.setText(tr("settings.calib_hint"))
        self._update_calib_buttons()
        self.refresh_calib_table()
        self._show_calib_status(*self._calib_status)
        plo, phi = self.limits.physical[RAIL]
        self.lbl_safety_title.setText(tr("settings.safety_title"))
        self.chk_collision.setText(tr("settings.chk_collision"))
        self.chk_floor.setText(tr("settings.chk_floor"))
        self.lbl_margin.setText(tr("settings.safety_margin"))
        self.lbl_safety_hint.setText(tr("settings.safety_hint"))
        self.refresh_safety_status()
        self.lbl_rail_title.setText(tr("settings.rail_title"))
        self.lbl_rail_min.setText(tr("settings.rail_min"))
        self.lbl_rail_max.setText(tr("settings.rail_max"))
        self.btn_rail_full.setText(tr("settings.btn_rail_full", lo=plo, hi=phi))
        self.lbl_rail_hint.setText(tr("settings.rail_hint", lo=plo, hi=phi, span=MIN_RAIL_SPAN))
        self.lbl_rail_ik.setText(tr("settings.rail_ik_label"))
        for i, mode in enumerate(RAIL_IK_MODES):
            self.cmb_rail_ik.setItemText(i, tr(RAIL_IK_TEXT[mode]))
        self.lbl_rail_travel.setText(tr("settings.rail_travel"))
        self.spn_rail_travel.setSpecialValueText(tr("settings.rail_travel_unlimited"))   # Hiện khi giá trị = 0
        self.lbl_rail_ik_hint.setText(tr("settings.rail_ik_hint"))
        self.lbl_ratio_title.setText(tr("settings.ratio_title"))
        self.lbl_ratio.setText(tr("settings.ratio_label"))
        self.spn_ratio.setSuffix(" " + tr("settings.ratio_unit"))
        self.btn_ratio_save.setText(tr("settings.btn_ratio_save"))
        self.btn_ratio_calib.setText(tr("settings.btn_ratio_calib"))
        self.lbl_ratio_hint.setText(tr("settings.ratio_hint", min=RAIL_CALIB_MIN_MM))
        self._show_ratio_status(*self._ratio_status)
        self._update_ratio_controls()
        self.lbl_home_title.setText(tr("settings.home_title"))
        self.lbl_home_hint.setText(tr("settings.home_hint"))
        self.btn_home_teach.setText(tr("settings.btn_home_teach"))
        self.btn_home_teach.setToolTip(tr("settings.tip_home_teach"))
        self.btn_home_zero.setText(tr("settings.btn_home_zero"))
        for i, lbl in self.home_labels.items():
            unit = tr("unit.mm") if i == 2 else tr("unit.deg")
            lbl.setText(f"{joint_name(i)} ({unit})")
        self.refresh_home_tcp()
        for theme_id, (btn, meta) in self.mode_buttons.items():
            names = meta.get("name", {})
            btn.setText(names.get(self.lang.code) or names.get("vi") or theme_id)
        self.lbl_view3d_title.setText(tr("settings.view3d_title"))
        self.lbl_view_bg.setText(tr("settings.view_bg_label"))
        for i in range(self.cmb_view_bg.count()):
            self.cmb_view_bg.setItemText(i, tr(VIEW_BG_TEXT[self.cmb_view_bg.itemData(i)]))
        self.lbl_view_links.setText(tr("settings.view_links_label"))
        for i, (_, lbl) in self.view_link_swatches.items():
            lbl.setText(self._view_link_name(i))
        self.btn_view_links_default.setText(tr("settings.btn_view_links_default"))
        self.btn_view_bg_default.setText(tr("settings.btn_view_bg_default"))
        self.lbl_view3d_hint.setText(tr("settings.view3d_hint"))
        self.refresh_view3d_controls()
        self.refresh_languages()

    def showEvent(self, event):
        # Quét lại thư mục assets/lang/ và các cổng COM mỗi lần mở trang (cắm thêm thiết bị không cần khởi động lại)
        self.refresh_languages()
        if self.link.state == "sim":
            self.refresh_ports()
        super().showEvent(event)

    def refresh_languages(self):
        self.cmb_language.blockSignals(True)
        self.cmb_language.clear()
        for code, name in self.lang.available_languages():
            self.cmb_language.addItem(name, code)
        self.cmb_language.setCurrentIndex(max(self.cmb_language.findData(self.lang.code), 0))
        self.cmb_language.blockSignals(False)

    def refresh_theme_controls(self):
        """Đánh dấu chế độ đang chọn và vẽ lại các ô màu (viền theo theme)"""
        btn, _ = self.mode_buttons.get(self.theme.theme_id, (None, None))
        if btn:
            btn.setChecked(True)
        accent = self.theme.accent
        border = color("text")
        self.swatch_current.setStyleSheet(
            f"QPushButton {{ background-color: {accent}; border: 3px solid {color('card_bg')}; border-radius: 20px; }}"
            f"QPushButton:hover {{ border-color: {color('border')}; }}")
        self.lbl_accent_hex.setText(accent)
        for sw, preset in self.preset_buttons:
            selected = QColor(preset).name().upper() == accent
            sw.setStyleSheet(f"QPushButton {{ background-color: {preset}; border-radius: 14px; "
                             f"border: {'3px solid ' + border if selected else '1px solid ' + color('border')}; }}")
            sw.setToolTip(preset)

    # =========================================================
    # NGÔN NGỮ / GIAO DIỆN
    # =========================================================
    def on_language_selected(self, index):
        code = self.cmb_language.itemData(index)
        if not code or code == self.lang.code:
            return
        old = self.lang.language_name()
        if self.lang.set_language(code):
            self.log.info(tr("log.settings.language", old=old, new=self.lang.language_name()))

    def on_theme_selected(self, theme_id):
        if theme_id == self.theme.theme_id:
            return
        self.theme.set_theme(theme_id)
        names = self.mode_buttons[theme_id][1].get("name", {})
        self.log.info(tr("log.settings.theme", name=names.get(self.lang.code) or names.get("vi") or theme_id))

    def on_accent_selected(self, value):
        before = self.theme.accent
        self.theme.set_accent(value)
        if self.theme.accent != before:
            self.log.info(tr("log.settings.accent", color=self.theme.accent))

    def pick_accent(self):
        """Chọn màu chủ đạo tuỳ ý bằng bảng màu"""
        dlg = QColorDialog(QColor(self.theme.accent), self)
        dlg.setWindowTitle(tr("settings.color_dialog_title"))
        if dlg.exec_() == QColorDialog.Accepted:
            self.on_accent_selected(dlg.currentColor().name())

    def random_accent(self):
        self.theme.random_accent()
        self.log.info(tr("log.settings.accent_random", color=self.theme.accent))

    def reset_accent(self):
        self.on_accent_selected(PRESET_ACCENTS[0])

    # =========================================================
    # KHUNG 3D: MÀU KHÂU VÀ NỀN
    # =========================================================
    @staticmethod
    def _view_link_name(i):
        if i == 1:
            return tr("settings.view_link_rail")
        if i == 2:
            return tr("settings.view_link_carriage")
        return tr("settings.view_link_joint", name=joint_name(i))

    def refresh_view3d_controls(self):
        """Ô chọn kiểu nền, các ô màu (viền theo theme) và nút Mặc định theo lựa chọn đang lưu"""
        view = self.view
        self.cmb_view_bg.setCurrentIndex(max(self.cmb_view_bg.findData(view.bg_mode), 0))
        border, hover = color("border"), color("text")

        def paint(sw, value):
            sw.setStyleSheet(f"QPushButton {{ background-color: {value}; border-radius: 14px; "
                             f"border: 1px solid {border}; }} QPushButton:hover {{ border: 2px solid {hover}; }}")
            sw.setToolTip(f"{tr('settings.tip_view_swatch')} ({value})")

        gradient = view.bg_mode == "gradient"
        for which, (sw, lbl) in self.view_bg_swatches.items():
            paint(sw, view.bg_top if which == "top" else view.bg_color)
            shown = gradient if which == "top" else view.bg_mode != "theme"
            sw.setVisible(shown)
            lbl.setVisible(shown)
            lbl.setText(tr("settings.view_bg_top") if which == "top" else
                        tr("settings.view_bg_bottom") if gradient else tr("settings.view_bg_color"))
        for i, (sw, _) in self.view_link_swatches.items():
            paint(sw, view.link_color(i))
        self.btn_view_links_default.setEnabled(not view.is_default_links())
        self.btn_view_bg_default.setEnabled(not view.is_default_background())

    def _pick_color(self, current, title):
        """Hộp chọn màu; trả về màu đã chọn hoặc None nếu huỷ"""
        dlg = QColorDialog(QColor(current), self)
        dlg.setWindowTitle(title)
        return dlg.currentColor().name() if dlg.exec_() == QColorDialog.Accepted else None

    def on_view_bg_mode(self, index):
        mode = self.cmb_view_bg.itemData(index)
        if self.view.set_background(mode=mode):
            self.log.info(tr("log.settings.view_bg", mode=tr(VIEW_BG_TEXT[mode])))

    def pick_view_bg(self, which):
        top = which == "top"
        name = self.view_bg_swatches[which][1].text()
        value = self._pick_color(self.view.bg_top if top else self.view.bg_color,
                                 tr("settings.view_color_dialog", name=name))
        if value and self.view.set_background(**({"top": value} if top else {"bg_color": value})):
            self.log.info(tr("log.settings.view_bg_color", name=name, color=value.upper()))

    def pick_view_link(self, i):
        name = self._view_link_name(i)
        value = self._pick_color(self.view.link_color(i), tr("settings.view_color_dialog", name=name))
        if value and self.view.set_link_color(i, value):
            self.log.info(tr("log.settings.view_link", name=name, color=value.upper()))

    def reset_view_links(self):
        if self.view.reset_link_colors():
            self.log.info(tr("log.settings.view_links_default"))

    def reset_view_bg(self):
        if self.view.reset_background():
            self.log.info(tr("log.settings.view_bg_default"))

    # =========================================================
    # KẾT NỐI ROBOT THẬT
    # =========================================================
    def refresh_ports(self):
        current = self.cmb_port.currentData() or self._saved_port
        self.cmb_port.clear()
        for name, desc in available_ports():
            self.cmb_port.addItem(f"{name}  –  {desc}" if desc else name, name)
        if self.cmb_port.count() == 0:
            self.cmb_port.addItem(tr("settings.no_ports"), None)
        idx = self.cmb_port.findData(current)
        self.cmb_port.setCurrentIndex(max(idx, 0))

    def on_serial_selected(self, *_):
        """Chọn cổng COM / baud trong ô -> lưu cho lần mở sau (và cho Tự kết nối). Chưa có cổng nào (ô "không có cổng")
        thì vẫn lưu baud, giữ cổng đã lưu"""
        port, baud = self.cmb_port.currentData() or self._saved_port, self.cmb_baud.currentData()
        if (port, baud) != load_serial_settings(DEFAULT_BAUD):
            self.log.info(tr("log.settings.serial", port=port or "-", baud=baud))
        self._saved_port = port
        save_serial_settings(port, baud)

    def _show_run_status(self, key, kwargs, state):
        self._run_status = (key, kwargs, state)
        self.lbl_run_status.setText(tr(key, **kwargs))
        set_state(self.lbl_run_status, state)

    def on_connect_clicked(self):
        """Nút Kết nối / Ngắt kết nối (chọn cổng COM KHÔNG tự kết nối)"""
        if self.link.state != "sim":
            self.link.disconnect_robot()
            self._run_status = ("settings.status_sim", {}, "info")     # Chủ động ngắt -> xoá báo lỗi cũ
            self.on_link_state(self.link.state)
            return
        port, baud = self.cmb_port.currentData(), self.cmb_baud.currentData()
        if not port:
            self._show_run_status("settings.status_no_port", {}, "error")
            return
        self._saved_port = port
        save_serial_settings(port, baud)
        self.link.connect_robot(port, baud)
        self.on_link_state(self.link.state)

    def on_link_state(self, state):
        """Đồng bộ nút / ô chọn / dòng trạng thái theo trạng thái kết nối"""
        connected = state != "sim"
        self.btn_connect.setText(tr("settings.btn_disconnect") if connected else tr("settings.btn_connect"))
        role = "accentOutlineSm" if connected else "accentFill"
        if self.btn_connect.property("role") != role:
            set_role(self.btn_connect, role)
            repolish(self.btn_connect)
        calibrating = getattr(self, "_reader", None) is not None
        for w in (self.cmb_port, self.cmb_baud, self.btn_refresh_ports):
            w.setEnabled(not connected and not calibrating)
        if hasattr(self, "cmb_motor_mode"):
            locked = connected or calibrating
            for w in (self.cmb_motor_mode, *self.mit_kp_spins.values(), *self.mit_kd_spins.values()):
                w.setEnabled(not locked)
                w.setToolTip(tr("settings.motor_mode_locked") if locked else "")
            if state != "connecting":
                self._load_motor_mode()           # Chế độ của kết nối vừa mở / của file sau khi ngắt kết nối
                self._load_release_hold()
        self.btn_connect.setEnabled(not calibrating)
        if hasattr(self, "btn_calib_start"):
            self._update_calib_buttons()
        if hasattr(self, "spn_ratio"):
            self._update_ratio_controls()
            if state != "connecting":
                self._load_ratio_value()          # Tỉ số của kết nối vừa mở / của file sau khi ngắt kết nối
        self.monitor.setVisible(state == "real")
        if state != "real":
            self.__dict__.pop("_motion", None)        # Kết nối lần sau đọc lại ngưỡng trong motor_config.json
        if state == "connecting":
            self._show_run_status("settings.status_connecting", {"port": self.link.port}, "warn")
        elif state == "real":
            self._show_run_status("settings.status_real", {"port": self.link.port, "info": self.link.info or "-"}, "ok")
        elif self._run_status[2] != "error":
            self._show_run_status("settings.status_sim", {}, "info")

    # ---------------- tự kết nối khi mở phần mềm ----------------
    def on_auto_connect_toggled(self, on):
        save_auto_connect(on)
        port, baud = self.cmb_port.currentData(), self.cmb_baud.currentData()
        if on and port:
            self._saved_port = port
            save_serial_settings(port, baud)           # Lần mở sau kết nối đúng cổng đang chọn
        self.log.info(tr("log.settings.auto_connect_on" if on else "log.settings.auto_connect_off",
                         port=port or "-"))

    def auto_connect(self):
        """Gọi lúc mở phần mềm khi đã bật Tự kết nối: kết nối cổng COM, baud đã lưu (cổng không có -> báo, ở mô phỏng)"""
        if not load_auto_connect() or self.link.state != "sim":
            return False
        port = self._saved_port
        if not port or self.cmb_port.findData(port) < 0:
            self.log.warning(tr("log.settings.auto_connect_no_port", port=port or "-"))
            self._show_run_status("settings.status_auto_no_port", {"port": port or "-"}, "error")
            return False
        self.cmb_port.setCurrentIndex(self.cmb_port.findData(port))
        self.log.info(tr("log.settings.auto_connect_start", port=port))
        self.on_connect_clicked()
        return True

    # ---------------- mức thả động cơ ----------------
    def _load_release_hold(self):
        self.link.config_path = self._motor_config_path
        values = self.link.release_hold_pct()
        for k, spin in self.release_hold_spins.items():
            spin.blockSignals(True)
            spin.setValue(values.get(k, 0.0))
            spin.blockSignals(False)

    def on_release_hold_changed(self, key):
        """Sửa xong ô lực giữ khi thả của khớp key (Enter / rời ô) -> lưu, áp dụng ngay"""
        err = self.link.set_release_hold(key, self.release_hold_spins[key].value())
        if err is not None:
            self.lbl_motor_mode_status.setText(tr(err[0], **err[1]))
            set_state(self.lbl_motor_mode_status, "error")
            self.lbl_motor_mode_status.show()
            self._load_release_hold()

    # ---------------- chế độ điều khiển động cơ ----------------
    def _load_motor_mode(self):
        """Ô chọn = chế độ đang dùng (kết nối đang chạy, hoặc config/motor_config.json khi mô phỏng)"""
        self.link.config_path = self._motor_config_path
        mode, _, _ = self.link.control_mode()
        gains = self.link.mit_gains()
        widgets = (self.cmb_motor_mode, *self.mit_kp_spins.values(), *self.mit_kd_spins.values())
        for w in widgets:
            w.blockSignals(True)
        self.cmb_motor_mode.setCurrentIndex(max(0, self.cmb_motor_mode.findData(mode)))
        for key in JOINT_IDS:
            kp, kd = gains[key]
            self.mit_kp_spins[key].setValue(kp)
            self.mit_kd_spins[key].setValue(kd)
        for w in widgets:
            w.blockSignals(False)
        self._update_motor_mode_hint()

    def _update_motor_mode_hint(self):
        mode = self.cmb_motor_mode.currentData()
        self.mit_gain_panel.setVisible(mode == "mit")
        self.lbl_mit_gain_hint.setVisible(mode == "mit")
        self.lbl_motor_mode_hint.setText(tr(CONTROL_MODE_HINT[mode]) + "\n" + tr("settings.motor_mode_note"))

    def on_motor_mode_selected(self, *_):
        """Chọn chế độ khác: hỏi xác nhận (thiết lập ảnh hưởng an toàn) rồi lưu; không đồng ý -> trả lại chế độ cũ"""
        old = self.link.control_mode()[0]
        new = self.cmb_motor_mode.currentData()
        if new != old and not confirm(self, tr("settings.dlg_motor_mode_title"),
                                      tr("settings.dlg_motor_mode_text", old=tr(CONTROL_MODE_TEXT[old]),
                                         new=tr(CONTROL_MODE_TEXT[new]))):
            self._load_motor_mode()
            return
        self.on_motor_mode_changed()

    def on_motor_mode_changed(self, *_):
        """Sửa mode hoặc một cặp Kp/Kd -> lưu riêng 7 cặp (dùng ở lần kết nối sau)."""
        self._update_motor_mode_hint()
        kp = {key: spin.value() for key, spin in self.mit_kp_spins.items()}
        kd = {key: spin.value() for key, spin in self.mit_kd_spins.items()}
        err = self.link.set_control_mode(self.cmb_motor_mode.currentData(), kp, kd)
        if err:
            self.lbl_motor_mode_status.setText(tr(err[0], **err[1]))
            set_state(self.lbl_motor_mode_status, "error")
            self.lbl_motor_mode_status.show()
            self._load_motor_mode()
        else:
            self.lbl_motor_mode_status.hide()

    def on_link_progress(self, text):
        """Đang kết nối: hiện bước đang làm (mở cổng, đọc encoder, STOP, bật lực từng động cơ)"""
        if self.link.state == "connecting":
            self._show_run_status("settings.status_connecting_step", {"port": self.link.port, "step": text}, "warn")

    def on_link_lost(self, reason):
        self._show_run_status("settings.status_lost", {"reason": reason}, "error")
        if self._pending_zero is not None:
            self._pending_zero = None
            self._show_calib_status("settings.calib_failed", {"err": reason}, "error")
            self._update_calib_buttons()

    def on_telemetry(self, tele):
        """Bảng giám sát 7 động cơ (5 lần/giây): vàng khi gần ngưỡng an toàn, đỏ khi vượt"""
        if not self.monitor.isVisible():
            return
        from hardware.motor_config import load_motion_limits
        if not hasattr(self, "_motion"):
            self._motion = load_motion_limits(path=self._motor_config_path)
        mo = self._motion

        def level(value, limit):
            return "error" if value >= limit else ("warn" if value >= MONITOR_WARN * limit else "ok")

        for i, cells in self.monitor_rows.items():
            t = tele.get(i)
            if t is None:
                continue
            unit = tr("unit.mm") if i == RAIL else tr("unit.deg")
            texts = [f"{t['pos']:.2f} {unit}", f"{t['err']:+.2f} {unit}", f"{t['vel']:+.1f} {unit}/s",
                     f"{t['torque']:+.2f} Nm ({t['torque_pct']:.0f}%)",
                     "–" if t["temp"] is None else f"{t['temp']:.0f} °C"]
            states = ["ok" if t["fresh"] else "warn", level(abs(t["err"]), t["lim"]), "ok",
                      level(t["torque_pct"] / 100, mo["torque_warn_ratio"]),
                      "ok" if t["temp"] is None else ("error" if t["temp"] >= mo["temp_stop_c"]
                                                      else "warn" if t["temp"] >= mo["temp_warn_c"] else "ok")]
            for lbl, text, st in zip(cells[1:], texts, states):
                lbl.setText(text)
                if lbl.property("state") != st:
                    set_state(lbl, st)

    # =========================================================
    # HIỆU CHỈNH GÓC 0 (ĐỒNG BỘ ENCODER VỚI MÔ HÌNH 3D)
    # =========================================================
    def _load_calib_config(self):
        try:
            _, self._calib_motors = load_motor_config(path=self._motor_config_path)
            return True
        except MotorConfigError as ex:
            self._calib_motors = {}
            self._show_calib_status("settings.calib_failed", {"err": ex}, "error")
            return False

    def _show_calib_status(self, key, kwargs, state):
        self._calib_status = (key, kwargs, state)
        self.lbl_calib_status.setText(tr(key, **kwargs))
        set_state(self.lbl_calib_status, state)

    def _update_calib_buttons(self):
        reading = self._reader is not None
        self.btn_calib_start.setText(tr("settings.btn_calib_stop") if reading else tr("settings.btn_calib_start"))
        self.btn_calib_start.setEnabled(reading or self.link.state == "sim")
        # Đang kết nối robot thật (động cơ có lực) -> nút bị khoá; chú thích cho biết cần ngắt kết nối trước
        self.btn_calib_start.setToolTip("" if reading or self.link.state == "sim" else tr("settings.calib_need_disconnect"))
        busy = self.link.state == "connecting" or self._pending_zero is not None or self.link.calibrating is not None
        self.btn_calib_all.setEnabled(not busy)
        for row in self.calib_rows.values():
            row[5].setEnabled(not busy)
        # Đổi chiều quay chỉ khi động cơ không có lực (chưa kết nối robot thật): đổi khi đang giữ lực thì lệnh hiện tại
        # ứng với góc động cơ khác -> động cơ nhảy
        can_flip = self.link.state == "sim" and not busy
        for key, btn in self.calib_dir_buttons.items():
            btn.setEnabled(can_flip and key in self._calib_motors)
            btn.setToolTip(tr("settings.tip_dir_button") if can_flip else tr("settings.dir_locked"))
        self.cmb_enc_pos.setEnabled(can_flip and bool(self._calib_motors))

    def _encoder_positive(self):
        m = next(iter(self._calib_motors.values()), None)
        return m.encoder_positive if m else DEFAULT_ENCODER_POSITIVE

    def refresh_calib_table(self):
        self.cmb_enc_pos.blockSignals(True)
        self.cmb_enc_pos.setCurrentIndex(max(self.cmb_enc_pos.findData(self._encoder_positive()), 0))
        self.cmb_enc_pos.blockSignals(False)
        for key, (lbl_j, lbl_id, lbl_enc, lbl_val, lbl_zero, _) in self.calib_rows.items():
            m = self._calib_motors.get(key)
            unit = tr("unit.mm") if key == RAIL else tr("unit.deg")
            lbl_j.setText(joint_name(key))
            lbl_id.setText(str(m.can_id) if m else "?")
            lbl_zero.setText(f"{m.zero_deg:.2f}" if m else "?")
            enc = self._calib_values.get(key)
            val = None if enc is None or m is None else self._calib_joint(key, enc)
            lbl_enc.setText("—" if enc is None else f"{enc:.2f}")
            lbl_val.setText("—" if val is None else f"{val:.2f} {unit}")
            self.calib_dir_buttons[key].setText(tr(DIRECTION_TEXT[m.cw]) if m else "?")
            turn = self._calib_turn.get(key)
            shown = turn is not None and time.monotonic() - turn[1] <= TURN_SHOW_S
            self.calib_turn_labels[key].setText(tr(TURN_TEXT[turn[0]]) if shown else "—")

    def _calib_joint(self, key, enc):
        """Góc encoder -> giá trị khớp. Sau khi tắt nguồn động cơ chỉ nhớ góc trong 1 vòng: chọn số vòng để giá trị
        nằm trong hành trình (giống lúc kết nối); không có lựa chọn nào thì hiện giá trị đổi thẳng"""
        m = self._calib_motors[key]
        lo, hi = self.limits.physical[key]
        found = m.resolve_turns(enc, lo, hi, self._calib_prefer.get(key))
        return found[1] if found else m.to_joint(enc)

    def on_calib_toggle(self):
        if self._reader is not None:
            self.stop_calib()
            self._show_calib_status("settings.calib_status_idle", {}, "info")
            return
        if self.link.state != "sim":
            self._show_calib_status("settings.calib_need_disconnect", {}, "error")
            return
        port, baud = self.cmb_port.currentData(), self.cmb_baud.currentData()
        if not port:
            self._show_calib_status("settings.status_no_port", {}, "error")
            return
        if not self._load_calib_config():
            return
        # Đọc encoder sẽ ngắt lực cả 7 động cơ (để xoay tay về tư thế 0) -> nhắc đỡ cánh tay trước
        if not confirm(self, tr("settings.dlg_release_title"), tr("settings.dlg_release_text")):
            return
        reader = EncoderReader(config_path=self._motor_config_path)
        reader.reading.connect(lambda values, r=reader: r is self._reader and self.on_calib_reading(values))
        reader.released.connect(lambda keys, r=reader: r is self._reader and self.on_calib_released(keys))
        reader.failed.connect(lambda err, r=reader: r is self._reader and self.on_calib_failed(err))
        ok, err = reader.start(port, baud)
        if not ok:
            self._show_calib_status("settings.calib_failed", {"err": err}, "error")
            return
        self._reader = reader
        self._calib_values = {}
        self._calib_last_enc, self._calib_turn = {}, {}
        self._calib_holding = None          # Chưa biết động cơ nào còn giữ lực (chờ kết quả STOP)
        self._calib_prefer = load_last_joints()
        self._calib_port = port
        self.log.info(tr("log.settings.calib_start", port=port))
        self._show_calib_status("settings.calib_status_reading", {"port": port}, "warn")
        self.on_link_state(self.link.state)

    def stop_calib(self, wait=False):
        """Dừng đọc encoder: luồng nền tự đóng cổng, không chặn giao diện (wait=True khi đóng phần mềm)"""
        if self._reader is None:
            return
        reader, self._reader = self._reader, None
        reader.stop(wait=wait)
        self.log.info(tr("log.settings.calib_stop", port=getattr(self, "_calib_port", "-")))
        self._calib_values = {}
        self._calib_last_enc, self._calib_turn = {}, {}
        self.refresh_calib_table()
        self.on_link_state(self.link.state)

    def on_calib_reading(self, values):
        self._track_turning(values)
        self._calib_values = dict(values)
        self.refresh_calib_table()
        self._update_calib_buttons()
        missing = [f"{m.joint} (CAN ID {m.can_id})" for key, m in self._calib_motors.items() if values.get(key) is None]
        # Động cơ trả lời nhưng chưa xác nhận ngắt lực -> vẫn giữ lực, chưa xoay tay được
        holding = [f"{self._calib_motors[k].joint} (CAN ID {self._calib_motors[k].can_id})"
                   for k in (self._calib_holding or []) if k in self._calib_motors and values.get(k) is not None]
        if missing:
            self._show_calib_status("settings.calib_status_missing", {"motors": ", ".join(missing)}, "error")
        elif holding:
            self._show_calib_status("settings.calib_status_holding", {"motors": ", ".join(holding)}, "error")
        elif self._calib_status[0] not in ("settings.calib_status_saved", "settings.dir_saved", "settings.enc_pos_saved"):
            self._show_calib_status("settings.calib_status_reading", {"port": self._calib_port}, "warn")
        # Mô hình 3D chạy theo robot thật (đổi encoder -> giá trị khớp theo config/motor_config.json)
        pose = {key: self._calib_joint(key, values[key]) for key in self._calib_motors if values.get(key) is not None}
        if pose:
            self.calib_pose.emit(pose)

    def _track_turning(self, values):
        """Chiều trục động cơ đang quay khi xoay tay (cột Đang quay): so góc encoder với lần đọc trước. Encoder 1 vòng
        nhảy 360 -> 0 khi quay qua mốc nên lấy độ lệch trong (−180°, 180°]"""
        now = time.monotonic()
        for key, enc in values.items():
            m = self._calib_motors.get(key)
            if enc is None or m is None:
                continue
            prev = self._calib_last_enc.get(key)
            self._calib_last_enc[key] = enc
            if prev is None:
                continue
            delta = (enc - prev + 180.0) % 360.0 - 180.0
            if abs(delta) >= TURN_MIN_DEG:
                self._calib_turn[key] = (rotation_sense(delta, m.encoder_positive), now)

    def on_direction_clicked(self, key):
        """Đổi chiều quay của khớp (direction 1 thuận <-> 0 ngược chiều kim đồng hồ) và lưu vào config/motor_config.json.
        Chỉ khi động cơ không có lực (chưa kết nối robot thật); đang đọc encoder thì mô hình 3D theo chiều mới ngay,
        robot thật dùng chiều mới từ lần kết nối sau"""
        m = self._calib_motors.get(key)
        if m is None or self.link.state != "sim" or self._pending_zero is not None:
            return
        old, new = m.cw, 0 if m.cw else 1
        try:
            save_direction(key, new, path=self._motor_config_path)
        except (OSError, ValueError, KeyError, StopIteration) as ex:
            self._show_calib_status("settings.dir_save_fail", {"err": ex}, "error")
            return
        if not self._load_calib_config():
            return
        self.log.info(tr("log.settings.dir_changed", joint=m.joint, old=tr(DIRECTION_TEXT[old]),
                         new=tr(DIRECTION_TEXT[new])))
        self._show_calib_status("settings.dir_saved", {"joint": m.joint, "value": tr(DIRECTION_TEXT[new])}, "ok")
        if self._calib_values:
            self.on_calib_reading(self._calib_values)       # Mô hình 3D theo chiều mới
        else:
            self.refresh_calib_table()
        self._update_calib_buttons()

    def on_encoder_positive_selected(self, index):
        """Đổi chiều làm encoder động cơ tăng (encoder_positive): đổi luôn direction của mọi khớp nên robot chạy y như
        cũ, chỉ nhãn thuận / ngược chiều kim đồng hồ (và cột Đang quay) đúng lại"""
        value, old = self.cmb_enc_pos.itemData(index), self._encoder_positive()
        if value == old or self.link.state != "sim" or self._pending_zero is not None or not self._calib_motors:
            self.refresh_calib_table()
            return
        try:
            save_encoder_positive(value, path=self._motor_config_path)
        except (OSError, ValueError, KeyError) as ex:
            self._show_calib_status("settings.dir_save_fail", {"err": ex}, "error")
            self.refresh_calib_table()
            return
        if not self._load_calib_config():
            return
        self._calib_turn = {}                               # Chiều vừa quay tính theo nhãn cũ
        self.log.info(tr("log.settings.enc_pos_changed", old=tr(ENC_POS_TEXT[old]), new=tr(ENC_POS_TEXT[value])))
        self._show_calib_status("settings.enc_pos_saved", {"value": tr(ENC_POS_TEXT[value])}, "ok")
        self.refresh_calib_table()
        self._update_calib_buttons()

    def on_calib_released(self, keys):
        """Kết quả ngắt lực (STOP có xác nhận) trước khi đọc encoder: keys = khớp còn giữ lực"""
        first = self._calib_holding is None
        self._calib_holding = list(keys)
        if not keys:
            self.log.info(tr("log.settings.calib_released"))
        elif first:
            names = ", ".join(self._calib_motors[k].joint for k in keys if k in self._calib_motors)
            self.log.warning(tr("log.settings.calib_holding", joints=names))
        if self._calib_values:
            self.on_calib_reading(self._calib_values)

    def on_calib_failed(self, err):
        self.stop_calib()
        self._show_calib_status("settings.calib_failed", {"err": err}, "error")
        self.log.warning(tr("settings.calib_failed", err=err))

    def start_zero_calib(self, keys):
        """Đặt 0 (1 khớp) / Đặt tất cả về 0: robot thật giữ lực tại chỗ, chuyển sang trang Move để dịch động cơ về đúng
        tư thế 0 của mô hình (đứng thẳng) rồi bấm OK. Chưa kết nối -> tự kết nối ở chế độ hiệu chỉnh (khớp đang ngoài
        giới hạn vì mốc cũ sai vẫn được giữ tại chỗ)"""
        keys = [k for k in JOINT_IDS if k in keys]
        if self._reader is not None:
            self.stop_calib(wait=True)                  # Nhả cổng COM cho kết nối điều khiển
        if self.link.state == "real":
            self._request_zero_calib(keys)
            return
        if self.link.state != "sim":
            return
        port, baud = self.cmb_port.currentData(), self.cmb_baud.currentData()
        if not port:
            self._show_calib_status("settings.status_no_port", {}, "error")
            return
        self._pending_zero = keys
        save_serial_settings(port, baud)
        self._show_calib_status("settings.calib_status_connecting", {"port": port}, "warn")
        if not self.link.connect_robot(port, baud, calibrate=True):
            self._pending_zero = None
        self.on_link_state(self.link.state)

    def _on_link_state_zero(self, state):
        """Kết nối để hiệu chỉnh xong -> sang trang Move"""
        if state == "real" and self._pending_zero is not None:
            keys, self._pending_zero = self._pending_zero, None
            self._request_zero_calib(keys)
        elif state == "sim":
            self._pending_zero = None
        self._update_calib_buttons()

    def _request_zero_calib(self, keys):
        self._show_calib_status("settings.calib_status_moving", {"joints": ", ".join(joint_name(k) for k in keys)}, "warn")
        self.zero_calib_requested.emit(keys)

    def _on_calib_changed(self, keys):
        """Hết hiệu chỉnh mốc 0 mà chưa lưu (CANCEL, ngắt kết nối) -> dòng trạng thái về bình thường"""
        if keys is None and self._calib_status[0] == "settings.calib_status_moving":
            self._show_calib_status("settings.calib_status_idle", {}, "info")
        self._update_calib_buttons()

    def on_zero_saved(self, zeros):
        """Đã lưu mốc 0 mới (OK ở trang Move): đọc lại cấu hình, cập nhật bảng"""
        old = {k: self._calib_motors[k].zero_deg for k in zeros if k in self._calib_motors}
        self._load_calib_config()
        changes = ", ".join(f"{joint_name(k)}: {old.get(k, 0.0):.2f}° → {v:.2f}°" for k, v in sorted(zeros.items()))
        self.log.info(tr("log.settings.calib", joints=changes))
        self._show_calib_status("settings.calib_status_saved",
                                {"joints": ", ".join(joint_name(k) for k in sorted(zeros))}, "ok")
        self.refresh_calib_table()

    # =========================================================
    # GIỚI HẠN TRỤC NGOÀI (RAY GX)
    # =========================================================
    def on_rail_edited(self, *_):
        lo, hi = self.spn_rail_min.value(), self.spn_rail_max.value()
        if self.limits.set_rail(lo, hi):
            self.lbl_rail_status.hide()
            self._rail_log_timer.start()
        else:
            self.lbl_rail_status.setText(tr("settings.rail_invalid", span=MIN_RAIL_SPAN))
            set_state(self.lbl_rail_status, "error")
            self.lbl_rail_status.show()

    # ---------------- tỉ số truyền ray GX ----------------
    def _load_ratio_value(self):
        """Ô tỉ số truyền = giá trị đang dùng (kết nối đang chạy, hoặc config/motor_config.json khi mô phỏng)"""
        try:
            self.link.config_path = self._motor_config_path
            value = self.link.rail_mm_per_rev()
        except (MotorConfigError, KeyError) as ex:
            self._show_ratio_status("settings.ratio_save_fail", {"err": ex}, "error")
            return
        self.spn_ratio.blockSignals(True)
        self.spn_ratio.setValue(value)
        self.spn_ratio.blockSignals(False)

    def _show_ratio_status(self, key, kwargs, state):
        self._ratio_status = (key, kwargs, state)
        self.lbl_ratio_status.setText(tr(key, **kwargs) if key else "")
        self.lbl_ratio_status.setVisible(bool(key))
        set_state(self.lbl_ratio_status, state)

    def _update_ratio_controls(self):
        """Đo tỉ số truyền cần robot thật đang chạy; nhập tay được cả khi mô phỏng (lưu cho lần kết nối sau)"""
        if not hasattr(self, "btn_ratio_calib"):
            return
        real = self.link.state == "real"
        busy = self.link.state == "connecting"
        self.btn_ratio_calib.setEnabled(real)
        self.btn_ratio_calib.setToolTip("" if real else tr("settings.ratio_need_real"))
        self.btn_ratio_save.setEnabled(not busy)
        self.spn_ratio.setEnabled(not busy)

    def on_ratio_save(self):
        """Lưu tỉ số truyền nhập tay (vd. bước vít me / chu vi puly đã biết)"""
        new = self.spn_ratio.value()
        try:
            old = self.link.rail_mm_per_rev()
        except (MotorConfigError, KeyError) as ex:
            self._show_ratio_status("settings.ratio_save_fail", {"err": ex}, "error")
            return
        if abs(new - old) < 5e-4:
            self._show_ratio_status("settings.ratio_unchanged", {}, "info")
            return
        if not confirm(self, tr("settings.dlg_ratio_title"),
                       tr("settings.dlg_ratio_text", old=old, new=new, pct=(new / old - 1) * 100)):
            self._load_ratio_value()
            return
        err = self.link.apply_rail_ratio(new)
        if err:
            self._show_ratio_status(err[0], err[1], "error")
            self._load_ratio_value()

    def on_ratio_calib(self):
        if self.link.state != "real":
            self._show_ratio_status("settings.ratio_need_real", {}, "error")
            return
        self._show_ratio_status("", {}, "info")
        self.rail_ratio_calib_requested.emit()

    def on_rail_ratio_saved(self, old, new):
        """Đã đổi và lưu tỉ số truyền ray (đo thực tế ở trang Move hoặc nhập tay): cập nhật ô, bảng mốc 0"""
        self._load_ratio_value()
        self._show_ratio_status("settings.ratio_saved", {"old": old, "new": new, "pct": (new / old - 1) * 100}, "ok")
        self._load_calib_config()
        self.refresh_calib_table()

    def rail_full_travel(self):
        plo, phi = self.limits.physical[RAIL]
        for spin, v in ((self.spn_rail_min, plo), (self.spn_rail_max, phi)):
            spin.blockSignals(True)
            spin.setValue(v)
            spin.blockSignals(False)
        self.on_rail_edited()

    def on_limits_changed(self):
        """Giới hạn ray đổi -> ô GX của điểm Home chỉ nhập được trong giới hạn mới"""
        lo, hi = self.limits.rail
        self.home_spins[RAIL].setRange(lo, hi)      # Điểm Home ngoài giới hạn mới -> tự kẹp vào trong (và được lưu)

    def log_rail(self):
        lo, hi = self.limits.rail
        self.log.info(tr("log.settings.rail", lo=lo, hi=hi))

    def on_rail_ik_edited(self, *_):
        """Đổi cách ray tham gia khi giải động học ngược -> bộ giải dùng ngay, lưu cho lần mở sau"""
        self.limits.set_rail_ik(self.cmb_rail_ik.currentData(), self.spn_rail_travel.value())
        self._update_rail_travel_enabled()
        self._rail_ik_log_timer.start()

    def _update_rail_travel_enabled(self):
        locked = self.cmb_rail_ik.currentData() == "locked"
        self.spn_rail_travel.setEnabled(not locked)      # Khoá ray thì quãng tối đa không có ý nghĩa
        self.lbl_rail_travel.setEnabled(not locked)

    def log_rail_ik(self):
        travel = self.limits.rail_max_travel
        self.log.info(tr("log.settings.rail_ik", mode=tr(RAIL_IK_TEXT[self.limits.rail_mode]),
                         travel=f"{travel:g} mm" if travel > 0 else tr("settings.rail_travel_unlimited")))

    # =========================================================
    # ĐIỂM HOME
    # =========================================================
    def home_point(self):
        return {i: spin.value() for i, spin in self.home_spins.items()}

    def set_home_values(self, q):
        """Đặt cả 7 ô cùng lúc (chỉ lưu / ghi log 1 lần)"""
        for i, spin in self.home_spins.items():
            spin.blockSignals(True)
            spin.setValue(q[i])
            spin.blockSignals(False)
        self.on_home_edited()

    def on_home_edited(self, *_):
        save_home_point(self.home_point())
        self.refresh_home_tcp()
        self._home_log_timer.start()

    def refresh_home_tcp(self):
        x, y, z = self._kinematics.tcp_pose(self.home_point())[:3, 3]
        self.lbl_home_tcp.setText(tr("settings.home_tcp", x=x, y=y, z=z))

    def home_zero(self):
        self.set_home_values({i: 0.0 for i in JOINT_IDS})

    def log_home(self):
        joints = ", ".join(f"{joint_name(i)}={v:.2f}" for i, v in self.home_point().items())
        self.log.info(tr("log.settings.home", joints=joints))
