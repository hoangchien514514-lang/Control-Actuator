import os
import json
import math
import time
import numpy as np
import pyvista as pv
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QPushButton, QListWidget,
                             QListWidgetItem, QAbstractItemView, QComboBox, QSpinBox, QDoubleSpinBox, QCheckBox, QFrame,
                             QFileDialog, QInputDialog, QMessageBox)
from PyQt5.QtCore import Qt, QMimeData, QTimer, QPoint, QStandardPaths, pyqtSignal
from PyQt5.QtGui import QPainter, QPen, QDrag, QFont
from ui.view3d import Robot3DMixin
from ui.widgets.splitter import ResizableSplitter
from hardware.robot_link import robot_link
from hardware.motor_config import load_motion_limits
from kinematics.collision import collision_guard, describe
from kinematics.control_robot import JOINT_IDS, rotation_error, synchronized_trajectory
from core.app_logger import get_logger
from core.i18n import tr, language_manager, joint_name
from core.theme import theme_manager, set_role, set_state, repolish, color, qcolor

# ==========================================
# TRANG PROGRAM: LẬP TRÌNH KÉO THẢ VỚI MoveJ / MoveL / Wait
#   - Dạy điểm: lưu tư thế hiện tại của robot thành điểm P1, P2...
#   - Kéo lệnh MoveJ / MoveL (hoặc kéo thẳng một điểm) vào chương trình, kéo để đổi thứ tự
#   - Chạy / tạm dừng / chạy từng lệnh / dừng, mô phỏng trên khung 3D
#   - MoveJ: nội suy trong không gian khớp, 7 khớp cùng tới đích (quỹ đạo bậc 5)
#   - MoveL: TCP đi đường thẳng, hướng xoay đều; mỗi chu kỳ giải động học ngược 7 trục
#   - Wait: robot đứng yên một khoảng thời gian (giây) rồi chạy lệnh tiếp theo
#   - Nơi chạy: Mô phỏng (chỉ khung 3D – đang kết nối robot thật thì robot đứng yên, chạy thử trước)
#               hoặc Chạy thật (gửi xuống 7 động cơ; cần bấm "Kết nối" ở trang Setting trước)
# ==========================================

TICK_MS = 20
MAX_CATCHUP_TICKS = 3       # Một nhịp đến trễ (máy bận, vẽ 3D lâu): đi bù tối đa 3 bước quỹ đạo để giữ đúng tốc độ
MOVEJ_SPEED = 45.0          # °/s của khớp quay đi xa nhất ở 100% tốc độ
MOVEJ_RAIL_SPEED = 100.0    # mm/s của ray GX ở 100% tốc độ
MOVEL_SPEED = 100.0         # mm/s ở 100% tốc độ
MOVEL_ROT_SPEED = 45.0      # °/s ở 100% tốc độ
MOVEL_MAX_DEV_MM = 2.0      # TCP lệch khỏi đường thẳng quá mức này -> dừng chương trình, báo lỗi
MOVEL_MAX_DEV_DEG = 1.0
# Bề rộng các cột (co giãn theo cửa sổ trong khoảng tối thiểu – tối đa)
LEFT_MIN_W = 220            # Bề rộng nhỏ nhất cột Lệnh + Điểm (kéo đường phân cách để đổi)
PROGRAM_MIN_W = 290         # Bề rộng nhỏ nhất cột Chương trình
MIME_TYPE = "application/x-robot-program"
COMMAND_TYPES = {"MoveJ": "program.cmd_movej", "MoveL": "program.cmd_movel", "Wait": "program.cmd_wait"}  # loại lệnh -> khoá mô tả
COMMAND_COLORS = {"MoveJ": ("cmd_movej_bg", "cmd_movej_fg"), "MoveL": ("cmd_movel_bg", "cmd_movel_fg"),
                  "Wait": ("cmd_wait_bg", "cmd_wait_fg")}  # màu theo theme
MOTION_TYPES = ("MoveJ", "MoveL")   # lệnh di chuyển: cần điểm đích và tốc độ
WAIT_DEFAULT_S = 1.0        # thời gian chờ mặc định khi kéo lệnh Wait vào chương trình
WAIT_MIN_S, WAIT_MAX_S = 0.1, 3600.0
TARGET_KEYS = {"sim": "program.target_sim", "real": "program.target_real"}        # nơi chạy -> tên hiển thị
RUN_ON_KEYS = {"sim": "log.program.on_sim", "real": "log.program.on_real"}        # nơi chạy -> đuôi dòng log
EDIT_FIELD_KEYS = {"type": "log.program.field_type", "point": "log.program.field_point",
                   "speed": "log.program.field_speed", "time": "log.program.field_time"}   # trường lệnh -> tên trong log
EDIT_LOG_DELAY_MS = 800     # Sửa ô tốc độ / thời gian liên tục -> chỉ ghi log giá trị cuối

def is_motion(cmd):
    return cmd["type"] in MOTION_TYPES

def wait_time(cmd):
    return float(cmd.get("time", WAIT_DEFAULT_S))

def smoothstep5(s):
    """Quỹ đạo bậc 5: vận tốc và gia tốc bằng 0 ở hai đầu"""
    return 10 * s**3 - 15 * s**4 + 6 * s**5

def axis_angle_matrix(rvec):
    """Công thức Rodrigues: véc-tơ trục*góc (rad) -> ma trận xoay 3x3"""
    th = float(np.linalg.norm(rvec))
    if th < 1e-12:
        return np.eye(3)
    kx, ky, kz = rvec / th
    K = np.array([[0, -kz, ky], [kz, 0, -kx], [-ky, kx, 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)

def make_card():
    """Thẻ trắng có tiêu đề; trả về (thẻ, layout, nhãn tiêu đề) — chữ tiêu đề đặt trong retranslate_ui"""
    card = set_role(QFrame(), "card")
    lay = QVBoxLayout(card)
    lay.setContentsMargins(10, 8, 10, 10)
    lay.setSpacing(6)
    lbl = set_role(QLabel(), "cardTitle")
    lay.addWidget(lbl)
    return card, lay, lbl

def make_button(slot, role="accentOutlineSm"):
    btn = set_role(QPushButton(), role)
    btn.setCursor(Qt.PointingHandCursor)
    btn.clicked.connect(slot)
    return btn

def ask_yes_no(parent, title, text):
    """Hộp hỏi Có / Không với chữ nút theo ngôn ngữ đang chọn"""
    box = QMessageBox(QMessageBox.Question, title, text, parent=parent)
    yes = box.addButton(tr("common.yes"), QMessageBox.YesRole)
    box.addButton(tr("common.no"), QMessageBox.NoRole)
    box.exec_()
    return box.clickedButton() is yes

def show_warning(parent, title, text):
    box = QMessageBox(QMessageBox.Warning, title, text, parent=parent)
    box.addButton(tr("common.ok"), QMessageBox.AcceptRole)
    box.exec_()

# ==========================================
# DANH SÁCH KÉO THẢ
# ==========================================
def _start_copy_drag(view, item, payload):
    """Kéo 1 dòng: ảnh kéo là chính dòng đó, chỉ dùng thao tác Copy để Qt không tự xoá dòng nguồn"""
    md = QMimeData()
    md.setData(MIME_TYPE, payload.encode())
    drag = QDrag(view)
    drag.setMimeData(md)
    pix = view.viewport().grab(view.visualItemRect(item))
    drag.setPixmap(pix)
    drag.setHotSpot(QPoint(pix.width() // 2, pix.height() // 2))
    drag.exec_(Qt.CopyAction)

class DragSourceList(QListWidget):
    """Bảng lệnh / danh sách điểm: chỉ kéo đi, không nhận thả"""
    def __init__(self, kind, parent=None):
        super().__init__(parent)
        self.kind = kind
        self.setDragEnabled(True)
        self.setDragDropMode(QAbstractItemView.DragOnly)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setTextElideMode(Qt.ElideRight)
        set_role(self, "list")

    def startDrag(self, actions):
        item = self.currentItem()
        if item is not None:
            _start_copy_drag(self, item, f"{self.kind}:{item.data(Qt.UserRole)}")

class ProgramListWidget(QListWidget):
    """Danh sách lệnh của chương trình: nhận thả lệnh / điểm, kéo để đổi thứ tự"""
    command_dropped = pyqtSignal(str, int)        # (MoveJ/MoveL, vị trí chèn)
    point_dropped = pyqtSignal(int, int, bool)    # (id điểm, dòng, True = gán cho lệnh tại dòng / False = chèn MoveJ mới)
    row_moved = pyqtSignal(int, int)              # (dòng nguồn, vị trí chèn)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setDragEnabled(True)
        self.setAcceptDrops(True)
        self.setDragDropMode(QAbstractItemView.DragDrop)
        set_role(self, "list")
        self._indicator = None      # ('line', y) hoặc ('box', rect) để vẽ vị trí thả

    def startDrag(self, actions):
        item = self.currentItem()
        if item is not None:
            _start_copy_drag(self, item, f"row:{self.row(item)}")

    @staticmethod
    def _payload(event):
        md = event.mimeData()
        if not md.hasFormat(MIME_TYPE):
            return None
        kind, _, value = bytes(md.data(MIME_TYPE)).decode().partition(":")
        return kind, value

    def _drop_target(self, pos, kind):
        """Trả về (dòng, gán_vào_lệnh): thả điểm vào giữa 1 lệnh = gán điểm, còn lại = chèn"""
        item = self.itemAt(pos)
        if item is None:
            return self.count(), False
        rect = self.visualItemRect(item)
        row = self.row(item)
        if kind == "point" and abs(pos.y() - rect.center().y()) < rect.height() * 0.3:
            return row, True
        return (row + 1 if pos.y() > rect.center().y() else row), False

    def _update_indicator(self, pos, kind):
        row, assign = self._drop_target(pos, kind)
        if assign:
            self._indicator = ("box", self.visualItemRect(self.item(row)))
        elif self.count() == 0:
            self._indicator = None
        elif row < self.count():
            self._indicator = ("line", self.visualItemRect(self.item(row)).top())
        else:
            self._indicator = ("line", self.visualItemRect(self.item(self.count() - 1)).bottom())
        self.viewport().update()

    def dragEnterEvent(self, event):
        if self._payload(event):
            event.setDropAction(Qt.CopyAction)
            event.accept()
        else:
            event.ignore()

    def dragMoveEvent(self, event):
        payload = self._payload(event)
        if not payload:
            event.ignore()
            return
        self._update_indicator(event.pos(), payload[0])
        event.setDropAction(Qt.CopyAction)
        event.accept()

    def dragLeaveEvent(self, event):
        self._indicator = None
        self.viewport().update()

    def dropEvent(self, event):
        payload = self._payload(event)
        self._indicator = None
        self.viewport().update()
        if not payload:
            event.ignore()
            return
        kind, value = payload
        row, assign = self._drop_target(event.pos(), kind)
        if kind == "row":
            self.row_moved.emit(int(value), row)
        elif kind == "cmd":
            self.command_dropped.emit(value, row)
        elif kind == "point":
            self.point_dropped.emit(int(value), row, assign)
        event.setDropAction(Qt.CopyAction)
        event.accept()

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self.viewport())
        if self.count() == 0:
            painter.setPen(qcolor("list_placeholder"))
            painter.drawText(self.viewport().rect(), Qt.AlignCenter | Qt.TextWordWrap, tr("program.empty_hint"))
        if self._indicator:
            painter.setPen(QPen(qcolor("accent"), 2))
            if self._indicator[0] == "line":
                y = self._indicator[1]
                painter.drawLine(4, y, self.viewport().width() - 4, y)
            else:
                painter.drawRoundedRect(self._indicator[1].adjusted(2, 1, -2, -1), 5, 5)

# ==========================================
# TRANG PROGRAM
# ==========================================
class ProgramPage(Robot3DMixin, QWidget):
    run_state_changed = pyqtSignal(str)     # 'idle' | 'running' | 'paused'
    teach_point_requested = pyqtSignal(int) # id điểm cần cập nhật -> cửa sổ chính chuyển sang trang Move

    def __init__(self):
        super().__init__()
        self.log = get_logger("Program")
        self.init_robot_config()
        self._safe_q = dict(self.joint_values)   # Tư thế an toàn cuối cùng (không va chạm)
        self._external_pose = False              # True: tư thế nhận từ trang khác / robot thật – không chặn
        collision_guard().lock_changed.connect(self._on_collision_lock_program)
        self.points = []            # [{'id': int, 'name': str, 'q': {khớp: giá trị}}]
        self.commands = []          # [{'type': 'MoveJ'|'MoveL', 'point': id|None, 'speed': %}]
        self._next_point_id = 1
        self.speed_ratio = 1.0      # Tỉ lệ tốc độ chung (thanh trượt % ở sidebar)
        self.state = "idle"
        self._updating_editor = False
        # Sửa lệnh: (dòng, trường, giá trị trước, giá trị mới) chờ ghi log
        self._pending_edit = None
        self._edit_log_timer = QTimer(self)
        self._edit_log_timer.setSingleShot(True)
        self._edit_log_timer.setInterval(EDIT_LOG_DELAY_MS)
        self._edit_log_timer.timeout.connect(self.flush_edit_log)
        # Trạng thái chạy
        self._timer = QTimer(self)
        self._timer.setInterval(TICK_MS)
        self._timer.setTimerType(Qt.PreciseTimer)     # Windows: timer thường 20 ms chạy thành ~31 ms
        self._timer.timeout.connect(self._tick)
        self._run_cmds, self._run_index, self._segment = [], 0, None
        self._from_program = True   # False khi chạy lệnh tạm (nút "Đi tới điểm")
        self._step_mode = False
        self._paused_q = None
        self._run_started = 0.0
        self._status = None         # (khoá ngôn ngữ, tham số, trạng thái) của dòng trạng thái -> dịch lại khi đổi ngôn ngữ
        self.run_target = "sim"     # Nơi chạy chương trình: 'sim' (mô phỏng) | 'real' (robot thật); luôn bắt đầu ở mô phỏng
        self._sim_preview = False   # Lượt chạy hiện tại là mô phỏng trong lúc đang kết nối robot thật (robot đứng yên)

        # Nền trang theo theme (style "page" trong assets/themes/style.qss)
        set_role(self, "page")
        self.setAttribute(Qt.WA_StyledBackground, True)
        main = QHBoxLayout(self)
        main.setContentsMargins(10, 10, 10, 10)
        main.setSpacing(10)
        # 3 cột kéo đổi kích thước được; cửa sổ to ra thì phần thêm dành cho khung 3D
        split = ResizableSplitter(Qt.Horizontal, "program")
        for build, ratio, stretch in ((self._build_left_column, 2, 0), (self._build_program_column, 3, 0),
                                      (self._build_view_card, 6, 1)):
            part = build()
            if not isinstance(part, QWidget):
                box = set_role(QWidget(), "transparent")
                part.setContentsMargins(0, 0, 0, 0)
                box.setLayout(part)
                part = box
            split.add(part, stretch=stretch, ratio=ratio)
        main.addWidget(split)

        self.setup_studio()
        self.add_link_actors()
        self.update_robot_posture()
        self.reset_view()
        self.refresh_points()
        self.refresh_program()
        self._set_state("idle")

        # Đổi ngôn ngữ / theme -> cập nhật ngay
        language_manager().language_changed.connect(self.retranslate_ui)
        theme_manager().theme_changed.connect(self.apply_theme)
        self.retranslate_ui()
        self.apply_theme()

    def retranslate_ui(self, *_):
        """Đặt lại toàn bộ chữ theo ngôn ngữ đang chọn (kể cả danh sách điểm / lệnh và dòng trạng thái)"""
        for lbl, key in self.card_titles:
            lbl.setText(tr(key))
        for i, name in enumerate(COMMAND_TYPES):
            item = self.palette.item(i)
            item.setText(f"{name}   –  {tr(COMMAND_TYPES[name])}")
            item.setToolTip(tr("program.cmd_tooltip", name=name))
        for widget, key in self.static_texts:
            widget.setText(tr(key))
        for widget, key in self.static_tooltips:
            widget.setToolTip(tr(key))
        self.btn_run.setText(tr("program.btn_resume") if self.state == "paused" else tr("program.btn_run"))
        self.update_robot_posture()
        self.refresh_points()
        if self._status:
            self._show_status(self._status[0], self._status[2], **self._status[1])

    def apply_theme(self):
        """Phần màu không nằm trong stylesheet: nền 3D, màu lệnh MoveJ / MoveL, nhãn điểm 3D"""
        self.apply_view_theme()
        for i, name in enumerate(COMMAND_TYPES):
            bg, fg = COMMAND_COLORS[name]
            self.palette.item(i).setBackground(qcolor(bg))
            self.palette.item(i).setForeground(qcolor(fg))
        self.refresh_points()

    # =========================================================
    # DỰNG GIAO DIỆN
    # =========================================================
    def _build_left_column(self):
        # Danh sách (widget, khoá) để đặt chữ / tooltip trong retranslate_ui
        self.card_titles, self.static_texts, self.static_tooltips = [], [], []
        col = QVBoxLayout()
        col.setSpacing(10)

        card, lay, title = make_card()
        self.card_titles.append((title, "program.card_commands"))
        card.setMinimumWidth(LEFT_MIN_W)
        self.palette = DragSourceList("cmd")
        self.palette.setFixedHeight(48 * len(COMMAND_TYPES))
        font = QFont(); font.setBold(True)
        for name in COMMAND_TYPES:
            item = QListWidgetItem(name)
            item.setData(Qt.UserRole, name)
            item.setFont(font)
            self.palette.addItem(item)
        lay.addWidget(self.palette)
        hint = set_role(QLabel(), "hint")
        self.static_texts.append((hint, "program.hint_palette"))
        lay.addWidget(hint)
        col.addWidget(card)

        card, lay, title = make_card()
        self.card_titles.append((title, "program.card_points"))
        card.setMinimumWidth(LEFT_MIN_W)
        self.point_list = DragSourceList("point")
        self.static_tooltips.append((self.point_list, "program.tip_point_list"))
        self.point_list.itemDoubleClicked.connect(lambda _: self.rename_point())
        lay.addWidget(self.point_list, stretch=1)
        grid = QGridLayout()
        grid.setSpacing(6)
        self.btn_add_point = make_button(self.add_point)
        grid.addWidget(self.btn_add_point, 0, 0, 1, 2)
        self.btn_update_point = make_button(self.update_point)
        self.btn_goto_point = make_button(self.goto_point)
        self.btn_rename_point = make_button(self.rename_point)
        self.btn_delete_point = make_button(self.delete_point)
        self.static_texts += [(self.btn_add_point, "program.btn_add_point"), (self.btn_update_point, "program.btn_update"),
                              (self.btn_goto_point, "program.btn_goto"), (self.btn_rename_point, "program.btn_rename"),
                              (self.btn_delete_point, "program.btn_delete")]
        self.static_tooltips += [(self.btn_add_point, "program.tip_add_point"), (self.btn_update_point, "program.tip_update"),
                                 (self.btn_goto_point, "program.tip_goto")]
        grid.addWidget(self.btn_update_point, 1, 0); grid.addWidget(self.btn_goto_point, 1, 1)
        grid.addWidget(self.btn_rename_point, 2, 0); grid.addWidget(self.btn_delete_point, 2, 1)
        lay.addLayout(grid)
        hint = set_role(QLabel(), "hint")
        hint.setWordWrap(True)
        self.static_texts.append((hint, "program.hint_points"))
        lay.addWidget(hint)
        col.addWidget(card, stretch=1)
        return col

    def _build_program_column(self):
        col = QVBoxLayout()
        card, lay, title = make_card()
        self.card_titles.append((title, "program.card_program"))
        card.setMinimumWidth(PROGRAM_MIN_W)

        files = QHBoxLayout()
        self.btn_new = make_button(self.new_program)
        self.btn_open = make_button(self.open_program)
        self.btn_save = make_button(self.save_program)
        self.static_texts += [(self.btn_new, "program.btn_new"), (self.btn_open, "program.btn_open"),
                              (self.btn_save, "program.btn_save")]
        for b in (self.btn_new, self.btn_open, self.btn_save):
            files.addWidget(b)
        files.addStretch()
        lay.addLayout(files)

        self.program_list = ProgramListWidget()
        self.program_list.command_dropped.connect(self.on_command_dropped)
        self.program_list.point_dropped.connect(self.on_point_dropped)
        self.program_list.row_moved.connect(self.on_row_moved)
        self.program_list.currentRowChanged.connect(lambda _: self.update_editor())
        lay.addWidget(self.program_list, stretch=1)

        # Bộ sửa lệnh đang chọn
        editor = QGridLayout()
        editor.setSpacing(6)
        self.cmb_type = QComboBox(); self.cmb_type.addItems(list(COMMAND_TYPES))
        self.cmb_point = QComboBox()
        self.spn_speed = QSpinBox(); self.spn_speed.setRange(1, 100); self.spn_speed.setSuffix(" %")
        self.spn_time = QDoubleSpinBox(); self.spn_time.setRange(WAIT_MIN_S, WAIT_MAX_S)
        self.spn_time.setDecimals(1); self.spn_time.setSingleStep(0.5); self.spn_time.setSuffix(" s")
        self.cmb_type.currentTextChanged.connect(lambda v: self._edit_selected("type", v))
        self.cmb_point.currentIndexChanged.connect(lambda _: self._edit_selected("point", self.cmb_point.currentData()))
        self.spn_speed.valueChanged.connect(lambda v: self._edit_selected("speed", v))
        self.spn_time.valueChanged.connect(lambda v: self._edit_selected("time", round(v, 1)))
        lbl_cmd, lbl_point = QLabel(), QLabel()
        self.lbl_speed, self.lbl_time = QLabel(), QLabel()
        self.static_texts += [(lbl_cmd, "program.lbl_command"), (lbl_point, "program.lbl_point"),
                              (self.lbl_speed, "program.lbl_speed"), (self.lbl_time, "program.lbl_time")]
        self.static_tooltips.append((self.spn_time, "program.tip_time"))
        editor.addWidget(lbl_cmd, 0, 0); editor.addWidget(self.cmb_type, 0, 1)
        editor.addWidget(lbl_point, 0, 2); editor.addWidget(self.cmb_point, 0, 3)
        # Tốc độ (MoveJ / MoveL) và thời gian chờ (Wait) dùng chung 1 ô, chỉ hiện ô phù hợp với lệnh đang chọn
        editor.addWidget(self.lbl_speed, 1, 0); editor.addWidget(self.spn_speed, 1, 1)
        editor.addWidget(self.lbl_time, 1, 0); editor.addWidget(self.spn_time, 1, 1)
        self.lbl_time.hide(); self.spn_time.hide()
        row_btns = QHBoxLayout()
        self.btn_up = make_button(lambda: self.move_selected(-1))
        self.btn_up.setText("▲")
        self.btn_down = make_button(lambda: self.move_selected(+1))
        self.btn_down.setText("▼")
        self.btn_del_cmd = make_button(self.delete_selected)
        self.static_texts.append((self.btn_del_cmd, "program.btn_delete_cmd"))
        for b in (self.btn_up, self.btn_down, self.btn_del_cmd):
            row_btns.addWidget(b)
        editor.addLayout(row_btns, 1, 2, 1, 2)
        lay.addLayout(editor)
        col.addWidget(card)
        return col

    def _build_view_card(self):
        card, lay, title = make_card()
        self.card_titles.append((title, "program.card_view"))
        bar = QHBoxLayout()
        # Nơi chạy chương trình: Mô phỏng / Chạy thật (nút gạt giống Basic / Step ở trang Move)
        target_bar = set_role(QFrame(), "modeBar")
        target_layout = QHBoxLayout(target_bar)
        target_layout.setContentsMargins(3, 3, 3, 3)
        target_layout.setSpacing(0)
        self.btn_target_sim = set_role(QPushButton(), "modeTab")
        self.btn_target_real = set_role(QPushButton(), "modeTab")
        for btn, target in ((self.btn_target_sim, "sim"), (self.btn_target_real, "real")):
            btn.setCursor(Qt.PointingHandCursor)
            btn.setProperty("active", target == "sim")
            btn.clicked.connect(lambda _, t=target: self.set_run_target(t))
            target_layout.addWidget(btn)
        self.static_texts += [(self.btn_target_sim, "program.target_sim"), (self.btn_target_real, "program.target_real")]
        self.static_tooltips += [(self.btn_target_sim, "program.tip_target_sim"),
                                 (self.btn_target_real, "program.tip_target_real")]
        self.btn_run = make_button(self.start, "accentFill")
        self.btn_pause = make_button(self.pause)
        self.btn_step = make_button(self.step)
        self.btn_stop = make_button(lambda: self.stop("program.status.stopped"))
        self.chk_loop = QCheckBox()
        self.static_texts += [(self.btn_pause, "program.btn_pause"), (self.btn_step, "program.btn_step"),
                              (self.btn_stop, "program.btn_stop"), (self.chk_loop, "program.chk_loop")]
        self.static_tooltips.append((self.btn_step, "program.tip_step"))
        for w in (self.btn_run, self.btn_pause, self.btn_step, self.btn_stop, self.chk_loop):
            bar.addWidget(w)
        self.chk_loop.toggled.connect(self.on_loop_toggled)
        bar.addStretch()
        self.lbl_tcp = set_role(QLabel(), "muted")
        # (nhãn TCP nằm ở dòng 2, cạnh dòng trạng thái, để thanh nút không ép cửa sổ rộng ra)
        lay.addLayout(bar)

        # Dòng 2: nơi chạy (Mô phỏng / Chạy thật) + dòng trạng thái
        row2 = QHBoxLayout()
        row2.addWidget(target_bar)
        row2.addSpacing(8)
        self.lbl_status = set_role(QLabel(), "statusBold")
        self.lbl_status.setWordWrap(True)
        row2.addWidget(self.lbl_status, stretch=1)
        row2.addWidget(self.lbl_tcp)
        lay.addLayout(row2)

        frame_3d = set_role(QFrame(), "view3d")
        self.layout_3d = QGridLayout(frame_3d)
        self.layout_3d.setContentsMargins(0, 0, 0, 0)
        self.plotter = self.create_plotter(frame_3d)
        self.layout_3d.addWidget(self.plotter.interactor, 0, 0)
        self.layout_3d.addWidget(self.create_navigation_panel(), 0, 0, Qt.AlignBottom | Qt.AlignRight)
        lay.addWidget(frame_3d, stretch=1)

        # Các phần bị khoá khi chương trình đang chạy / tạm dừng
        self.edit_widgets = [self.palette, self.point_list, self.btn_add_point, self.btn_update_point,
                             self.btn_goto_point, self.btn_rename_point, self.btn_delete_point,
                             self.btn_new, self.btn_open, self.program_list, self.cmb_type, self.cmb_point,
                             self.spn_speed, self.spn_time, self.btn_up, self.btn_down, self.btn_del_cmd,
                             self.btn_target_sim, self.btn_target_real]
        return card

    def showEvent(self, event):
        super().showEvent(event)
        self.request_render()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Delete and self.state == "idle" and self.program_list.hasFocus():
            self.delete_selected()
        else:
            super().keyPressEvent(event)

    # =========================================================
    # ROBOT & 3D
    # =========================================================
    def update_robot_posture(self):
        # Kiểm tra va chạm trước khi áp dụng tư thế mới: va chạm -> giữ tư thế an toàn cuối, dừng chương trình
        if not self._external_pose and self.joint_values != self._safe_q \
                and not collision_guard().allow(self.joint_values):
            self.joint_values.update(self._safe_q)
        self._safe_q = dict(self.joint_values)
        matrices = self.compute_link_matrices()
        for i, M in matrices.items():
            if i in self.actors:
                self.actors[i].user_matrix = M
        x, y, z = matrices[8][:3, 3]
        self.lbl_tcp.setText(tr("program.tcp", x=x, y=y, z=z))
        # Chọn "Chạy thật": trang đang hiển thị gửi tư thế xuống robot. Chọn "Mô phỏng": robot thật đứng yên
        if self.isVisible() and self.run_target == "real":
            robot_link().command(self.joint_values)
        self.request_render()

    def set_joints(self, q):
        self.joint_values.update(q)
        self.update_robot_posture()

    def sync_joints(self, q):
        """Nhận tư thế robot từ trang khác (Move) khi mở trang Program"""
        if self.state != "running":
            self._set_external(q)

    def _set_external(self, q):
        """Đặt tư thế nhận từ nơi khác (không qua kiểm tra va chạm – đó là tư thế thật / đã kiểm tra)"""
        self._external_pose = True
        try:
            self.set_joints(dict(q))
        finally:
            self._external_pose = False

    def _on_collision_lock_program(self, locked):
        """Va chạm / dừng khẩn cấp / lệch bám (ở bất kỳ đâu) trong lúc chạy chương trình -> dừng chương trình"""
        if locked and self.state != "idle":
            guard = collision_guard()
            if guard.hits:
                self.stop("program.status.collision", "error", i=self._run_index + 1, parts=describe(guard.hits))
            else:
                self.stop("program.status.safety_stop", "error", i=self._run_index + 1, reason=guard.lock_text())

    def update_markers(self):
        """Vẽ các điểm đã dạy (chấm cam + tên) trên khung 3D"""
        if not self.points:
            self.plotter.remove_actor("waypoints", render=False)
            self.plotter.remove_actor("waypoint_labels", render=False)
        else:
            pos = np.array([self.kinematics.tcp_pose(p["q"])[:3, 3] for p in self.points])
            self.plotter.add_mesh(pv.PolyData(pos), color=color("waypoint"), point_size=14, render_points_as_spheres=True,
                                  name="waypoints", reset_camera=False, render=False, pickable=False)
            self.plotter.add_point_labels(pos, [p["name"] for p in self.points], font_size=12, bold=True,
                                          text_color=color("waypoint_label_text"), show_points=False, shape_opacity=0.6,
                                          shape_color=color("waypoint_label_bg"), always_visible=True,
                                          name="waypoint_labels", reset_camera=False, render=False)
        self.request_render()

    # =========================================================
    # ĐIỂM
    # =========================================================
    def point_by_id(self, pid):
        return next((p for p in self.points if p["id"] == pid), None)

    def point_name(self, pid):
        p = self.point_by_id(pid)
        return p["name"] if p else None

    def command_target(self, c):
        """Phần mô tả sau tên lệnh trong log: tên điểm, thời gian chờ, hoặc '(chưa chọn điểm)'"""
        if not is_motion(c):
            return f"{wait_time(c):.1f} s"
        return self.point_name(c["point"]) or tr("program.log_no_point")

    def selected_point(self):
        item = self.point_list.currentItem()
        return self.point_by_id(item.data(Qt.UserRole)) if item else None

    def refresh_points(self, select_id=None):
        if select_id is None and self.selected_point():
            select_id = self.selected_point()["id"]
        self.point_list.clear()
        for p in self.points:
            x, y, z = self.kinematics.tcp_pose(p["q"])[:3, 3]
            item = QListWidgetItem(tr("program.point_item", name=p['name'], x=x, y=y, z=z))
            item.setData(Qt.UserRole, p["id"])
            item.setToolTip(", ".join(f"{joint_name(i)}={p['q'][i]:.2f}" for i in JOINT_IDS))
            self.point_list.addItem(item)
            if p["id"] == select_id:
                self.point_list.setCurrentItem(item)
        has_sel = bool(self.points)
        for b in (self.btn_update_point, self.btn_goto_point, self.btn_rename_point, self.btn_delete_point):
            b.setEnabled(has_sel and self.state == "idle")
        self.update_markers()
        self.refresh_program()

    def add_point(self):
        pid = self._next_point_id
        self._next_point_id += 1
        p = {"id": pid, "name": f"P{pid}", "q": dict(self.joint_values)}
        self.points.append(p)
        x, y, z = self.kinematics.tcp_pose(p["q"])[:3, 3]
        self.log.info(tr("log.program.add_point", name=p["name"], x=x, y=y, z=z))
        self.refresh_points(select_id=pid)

    def update_point(self):
        """Mở trang Move để người dùng di chuyển robot; vị trí được lưu khi bấm OK (set_point_joints)"""
        p = self.selected_point()
        if p:
            self.teach_point_requested.emit(p["id"])

    def set_point_joints(self, pid, q):
        p = self.point_by_id(pid)
        if not p:
            return
        p["q"] = dict(q)
        x, y, z = self.kinematics.tcp_pose(p["q"])[:3, 3]
        self.log.info(tr("log.program.update_point", name=p["name"], x=x, y=y, z=z))
        self.refresh_points(select_id=pid)

    def rename_point(self):
        p = self.selected_point()
        if not p or self.state != "idle":
            return
        dlg = QInputDialog(self)
        dlg.setWindowTitle(tr("program.dlg_rename_title"))
        dlg.setLabelText(tr("program.dlg_rename_label"))
        dlg.setTextValue(p["name"])
        dlg.setOkButtonText(tr("common.ok"))
        dlg.setCancelButtonText(tr("common.cancel"))
        ok = dlg.exec_() == QInputDialog.Accepted
        name = dlg.textValue().strip()
        if ok and name and name != p["name"]:
            self.log.info(tr("log.program.rename", old=p["name"], new=name))
            p["name"] = name
            self.refresh_points()

    def delete_point(self):
        p = self.selected_point()
        if not p:
            return
        used = sum(c["point"] == p["id"] for c in self.commands)
        if used and not ask_yes_no(self, tr("program.dlg_delete_title"),
                                   tr("program.dlg_delete_text", name=p["name"], n=used)):
            return
        for c in self.commands:
            if c["point"] == p["id"]:
                c["point"] = None
        self.points.remove(p)
        self.log.info(tr("log.program.delete_point", name=p["name"]))
        self.refresh_points()

    def goto_point(self):
        p = self.selected_point()
        if p:
            self._begin_run([{"type": "MoveJ", "point": p["id"], "speed": 100}], from_program=False)

    # =========================================================
    # CHƯƠNG TRÌNH
    # =========================================================
    def default_point_id(self):
        p = self.selected_point() or (self.points[-1] if self.points else None)
        return p["id"] if p else None

    def refresh_program(self, select=None):
        if select is None:
            select = self.program_list.currentRow()
        running_row = self._run_index if (self.state != "idle" and self._from_program) else -1
        self.program_list.blockSignals(True)
        self.program_list.clear()
        for i, c in enumerate(self.commands):
            marker = "▶ " if i == running_row else ""
            if is_motion(c):
                name = self.point_name(c["point"])
                text = f"{marker}{i + 1:>2}.   {c['type']}   →   {name or tr('program.no_point')}      {c['speed']}%"
            else:
                name = True     # Wait không cần điểm
                text = f"{marker}{i + 1:>2}.   {c['type']}   {wait_time(c):.1f} s"
            item = QListWidgetItem(text)
            bg, fg = COMMAND_COLORS[c["type"]]
            item.setBackground(qcolor(bg))
            item.setForeground(qcolor(fg if name else "cmd_missing_fg"))
            if i == running_row:
                f = item.font(); f.setBold(True); item.setFont(f)
            self.program_list.addItem(item)
        if 0 <= select < len(self.commands):
            self.program_list.setCurrentRow(select)
        self.program_list.blockSignals(False)
        self.update_editor()

    def update_editor(self):
        row = self.program_list.currentRow()
        has = 0 <= row < len(self.commands)
        self._updating_editor = True
        self.cmb_point.clear()
        self.cmb_point.addItem(tr("program.cmb_no_point"), None)
        for p in self.points:
            self.cmb_point.addItem(p["name"], p["id"])
        if has:
            c = self.commands[row]
            self.cmb_type.setCurrentText(c["type"])
            idx = self.cmb_point.findData(c["point"])
            self.cmb_point.setCurrentIndex(max(idx, 0))
            self.spn_speed.setValue(c["speed"])
            self.spn_time.setValue(wait_time(c))
        self._updating_editor = False
        is_wait = has and not is_motion(self.commands[row])
        for w in (self.lbl_speed, self.spn_speed):
            w.setVisible(not is_wait)
        for w in (self.lbl_time, self.spn_time):
            w.setVisible(is_wait)
        editable = has and self.state == "idle"
        for w in (self.cmb_type, self.spn_speed, self.spn_time, self.btn_del_cmd):
            w.setEnabled(editable)
        self.cmb_point.setEnabled(editable and not is_wait)
        self.btn_up.setEnabled(editable and row > 0)
        self.btn_down.setEnabled(editable and row < len(self.commands) - 1)

    def _edit_selected(self, field, value):
        row = self.program_list.currentRow()
        if self._updating_editor or not (0 <= row < len(self.commands)):
            return
        old = self.commands[row].get(field)
        if old != value:
            self.commands[row][field] = value
            if field == "type" and value == "Wait":
                self.commands[row].setdefault("time", WAIT_DEFAULT_S)
            self._queue_edit_log(row, field, old, value)
            self.refresh_program(select=row)

    # ---------------- ghi log sửa lệnh (bấm giữ mũi tên ô số -> chỉ ghi giá trị cuối) ----------------
    def _queue_edit_log(self, row, field, old, new):
        pending = self._pending_edit
        if pending and pending[:2] != (row, field):
            self.flush_edit_log()
            pending = None
        self._pending_edit = (row, field, pending[2] if pending else old, new)
        self._edit_log_timer.start()

    def _edit_value_text(self, field, value):
        if field == "point":
            return self.point_name(value) or tr("program.log_no_point")
        if field == "speed":
            return f"{value}%"
        if field == "time":
            return f"{float(value if value is not None else WAIT_DEFAULT_S):.1f} s"
        return str(value)

    def flush_edit_log(self):
        """Ghi ngay dòng log của lần sửa lệnh đang chờ (trước khi đổi thứ tự, xoá, lưu, chạy chương trình)"""
        self._edit_log_timer.stop()
        pending, self._pending_edit = self._pending_edit, None
        if pending is None or pending[2] == pending[3]:
            return
        row, field, old, new = pending
        self.log.info(tr("log.program.edit_cmd", i=row + 1, field=tr(EDIT_FIELD_KEYS[field]),
                         old=self._edit_value_text(field, old), new=self._edit_value_text(field, new)))

    def on_command_dropped(self, ctype, row):
        if ctype in MOTION_TYPES:
            cmd = {"type": ctype, "point": self.default_point_id(), "speed": 100}
        else:
            cmd = {"type": ctype, "point": None, "speed": 100, "time": WAIT_DEFAULT_S}
        self.commands.insert(row, cmd)
        self.log.info(tr("log.program.add_cmd", i=row + 1, type=ctype, name=self.command_target(cmd)))
        self.refresh_program(select=row)

    def on_point_dropped(self, pid, row, assign):
        if assign and 0 <= row < len(self.commands) and not is_motion(self.commands[row]):
            row, assign = row + 1, False    # Thả điểm lên lệnh Wait -> thêm MoveJ ngay sau lệnh đó
        if assign and 0 <= row < len(self.commands):
            self.commands[row]["point"] = pid
            self.log.info(tr("log.program.assign", name=self.point_name(pid), i=row + 1))
        else:
            self.commands.insert(row, {"type": "MoveJ", "point": pid, "speed": 100})
            self.log.info(tr("log.program.add_cmd", i=row + 1, type="MoveJ", name=self.point_name(pid)))
        self.refresh_program(select=row)

    def _log_move(self, src, dst):
        c = self.commands[dst]
        self.log.info(tr("log.program.move_cmd", a=src + 1, b=dst + 1, type=c["type"], name=self.command_target(c)))

    def on_row_moved(self, src, dst):
        self.flush_edit_log()
        if dst > src:
            dst -= 1
        if dst != src:
            self.commands.insert(dst, self.commands.pop(src))
            self._log_move(src, dst)
        self.refresh_program(select=dst)

    def move_selected(self, delta):
        self.flush_edit_log()
        row = self.program_list.currentRow()
        dst = row + delta
        if 0 <= row < len(self.commands) and 0 <= dst < len(self.commands):
            self.commands[row], self.commands[dst] = self.commands[dst], self.commands[row]
            self._log_move(row, dst)
            self.refresh_program(select=dst)

    def on_loop_toggled(self, on):
        self.log.info(tr("log.program.loop", state=tr("common.on") if on else tr("common.off")))

    def delete_selected(self):
        self.flush_edit_log()
        row = self.program_list.currentRow()
        if 0 <= row < len(self.commands):
            c = self.commands.pop(row)
            self.log.info(tr("log.program.delete_cmd", i=row + 1, type=c["type"], name=self.command_target(c)))
            self.refresh_program(select=min(row, len(self.commands) - 1))

    # ---------------- lưu / mở ----------------
    @staticmethod
    def default_program_dir():
        docs = QStandardPaths.writableLocation(QStandardPaths.DocumentsLocation) or os.path.expanduser("~")
        return os.path.join(docs, "RobotStudio_Programs")

    def new_program(self):
        self.flush_edit_log()
        if (self.commands or self.points) and not ask_yes_no(self, tr("program.dlg_new_title"), tr("program.dlg_new_text")):
            return
        self.points, self.commands, self._next_point_id = [], [], 1
        self.log.info(tr("log.program.new"))
        self.refresh_points()

    def save_program(self):
        self.flush_edit_log()
        os.makedirs(self.default_program_dir(), exist_ok=True)
        path, _ = QFileDialog.getSaveFileName(self, tr("program.dlg_save_title"),
                                              os.path.join(self.default_program_dir(), tr("program.default_filename")),
                                              tr("program.file_filter"))
        if not path:
            return
        data = {"version": 1,
                "points": [{"id": p["id"], "name": p["name"], "q": {str(i): p["q"][i] for i in JOINT_IDS}} for p in self.points],
                "commands": self.commands}
        try:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            self.log.info(tr("log.program.saved", np=len(self.points), nc=len(self.commands), path=path))
        except OSError as ex:
            self.log.error(tr("log.program.save_failed", err=ex))
            show_warning(self, tr("program.dlg_save_title"), tr("program.save_failed", err=ex))

    def open_program(self):
        self.flush_edit_log()
        path, _ = QFileDialog.getOpenFileName(self, tr("program.dlg_open_title"), self.default_program_dir(),
                                              tr("program.file_filter"))
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            points = [{"id": int(p["id"]), "name": str(p["name"]),
                       "q": {i: float(p["q"][str(i)]) for i in JOINT_IDS}} for p in data["points"]]
            ids = {p["id"] for p in points}
            commands = [self._parse_command(c, ids) for c in data["commands"]]
        except (OSError, ValueError, KeyError, TypeError) as ex:
            self.log.error(tr("log.program.open_invalid", path=path, err=ex))
            show_warning(self, tr("program.dlg_open_title"), tr("program.open_invalid", err=ex))
            return
        self.points, self.commands = points, commands
        self._next_point_id = max(ids, default=0) + 1
        self.log.info(tr("log.program.opened", np=len(points), nc=len(commands), path=path))
        self.refresh_points()
        self.refresh_program(select=0)

    @staticmethod
    def _parse_command(c, ids):
        cmd = {"type": c["type"] if c["type"] in COMMAND_TYPES else "MoveJ",
               "point": c["point"] if c.get("point") in ids else None,
               "speed": int(min(100, max(1, c.get("speed", 100))))}
        if cmd["type"] == "Wait":
            cmd["time"] = round(min(WAIT_MAX_S, max(WAIT_MIN_S, float(c.get("time", WAIT_DEFAULT_S)))), 1)
        return cmd

    # =========================================================
    # CHẠY CHƯƠNG TRÌNH
    # =========================================================
    def set_speed_percent(self, pct):
        self.speed_ratio = pct / 100

    def set_run_target(self, target):
        """Chọn chạy chương trình trên mô phỏng hay robot thật (chỉ đổi được khi chương trình đang dừng)"""
        if target == self.run_target or self.state != "idle":
            return
        self.run_target = target
        for btn, t in ((self.btn_target_sim, "sim"), (self.btn_target_real, "real")):
            btn.setProperty("active", t == target)
            repolish(btn)
        self.log.info(tr("log.program.target", target=tr(TARGET_KEYS[target])))
        # Không tự kết nối: người dùng kết nối robot ở trang Setting (nút "Kết nối")
        self.refresh_target_status()

    def refresh_target_status(self, *_):
        """Dòng trạng thái cho biết chương trình sẽ chạy ở đâu (chỉ khi chương trình đang dừng)"""
        if self.state != "idle":
            return
        link = robot_link()
        if self.run_target == "real":
            if link.state == "real":
                self._show_status("program.status.real_ready", "warn", port=link.port)
            elif link.state == "connecting":
                self._show_status("program.status.real_connecting", "warn", port=link.port)
            else:
                self._show_status("program.status.real_not_connected", "error")
        elif link.state == "real":
            self._show_status("program.status.sim_while_connected", "info")

    def _set_state(self, state):
        self.state = state
        idle = state == "idle"
        for w in self.edit_widgets:
            w.setEnabled(idle)
        self.btn_run.setText(tr("program.btn_resume") if state == "paused" else tr("program.btn_run"))
        self.btn_run.setEnabled(state != "running")
        self.btn_pause.setEnabled(state == "running")
        self.btn_stop.setEnabled(not idle)
        self.btn_step.setEnabled(state != "running")
        if idle:
            self.refresh_points()
        self.run_state_changed.emit(state)

    def _show_status(self, key, state="info", **kwargs):
        """Dòng trạng thái theo khoá ngôn ngữ; state = info / ok / warn / error (màu theo theme)"""
        self._status = (key, kwargs, state)
        self.lbl_status.setText(tr(key, **kwargs))
        set_state(self.lbl_status, state)

    def toggle_run(self):
        if self.state == "running":
            self.pause()
        else:
            self.start()

    def start(self):
        if self.state == "paused":
            self._step_mode = False
            self._resume()
        elif self.state == "idle":
            self._begin_run(list(self.commands), from_program=True)

    def step(self):
        if self.state == "paused":
            self._step_mode = True
            self._resume()
        elif self.state == "idle":
            start = max(self.program_list.currentRow(), 0)
            self._begin_run(list(self.commands), from_program=True, start=start, step_mode=True)

    def _begin_run(self, cmds, from_program, start=0, step_mode=False):
        self.flush_edit_log()
        if not cmds:
            self._show_status("program.status.empty", "warn")
            return
        for i, c in enumerate(cmds):
            if is_motion(c) and self.point_by_id(c["point"]) is None:
                self._show_status("program.status.missing_point", "error", i=i + 1)
                self.program_list.setCurrentRow(i)
                self.log.warning(tr("log.program.missing", i=i + 1))
                return
            # Điểm nằm ngoài giới hạn khớp đang áp dụng (vd. hành trình ray GX vừa bị thu hẹp ở trang Setting)
            if is_motion(c):
                p = self.point_by_id(c["point"])
                for j in JOINT_IDS:
                    lo, hi = self.limits[j]
                    if not lo - 1e-6 <= p["q"][j] <= hi + 1e-6:
                        kwargs = dict(i=i + 1, name=p["name"],
                                      joint=joint_name(j), value=p["q"][j], lo=lo, hi=hi)
                        self._show_status("program.status.point_out_of_range", "error", **kwargs)
                        if from_program:
                            self.program_list.setCurrentRow(i)
                        self.log.warning(tr("program.status.point_out_of_range", **kwargs))
                        return
        if collision_guard().locked:
            self._show_status("program.status.locked", "error")
            return
        link = robot_link()
        if self.run_target == "real":
            if not link.is_real:
                self.refresh_target_status()
                self.log.warning(tr("log.program.real_refused"))
                return
            if not ask_yes_no(self, tr("program.dlg_real_title"),
                              tr("program.dlg_real_text", pct=round(self.speed_ratio * 100))):
                return
        # Mô phỏng trong lúc đang kết nối robot thật: robot đứng yên, chạy xong trả khung 3D về vị trí thật
        self._sim_preview = self.run_target == "sim" and link.is_real
        self._run_cmds = [dict(c) for c in cmds]
        self._run_index, self._segment = start, None
        self._from_program, self._step_mode = from_program, step_mode
        self._run_started = time.monotonic()
        if from_program:
            self.log.info(tr("log.program.run", start=start + 1, n=len(cmds), pct=round(self.speed_ratio * 100),
                             loop=tr("log.program.loop_suffix") if self.chk_loop.isChecked() else "",
                             target=tr(RUN_ON_KEYS[self.run_target])))
        self._set_state("running")
        self._timer.start()

    def pause(self):
        if self.state != "running":
            return
        self._timer.stop()
        self._paused_q = dict(self.joint_values)
        self._set_state("paused")
        self._show_status("program.status.paused", "warn")
        self.refresh_program(select=self._run_index)
        if not self._step_mode:
            self.log.info(tr("log.program.pause", i=self._run_index + 1))

    def _resume(self):
        if self._segment is not None and self._segment["kind"] == "W":
            # Đang chờ: giữ thời gian còn lại, không tính khoảng thời gian tạm dừng
            self._segment["last"] = time.monotonic()
        elif self._segment is not None:
            self._segment.pop("clock", None)        # Không đi bù khoảng thời gian tạm dừng
        elif self._paused_q != self.joint_values:
            # Robot bị điều khiển ở trang khác trong lúc tạm dừng -> lập lại quỹ đạo của lệnh hiện tại từ tư thế mới
            self._segment = None
        if not self._step_mode:
            self.log.info(tr("log.program.resume", i=self._run_index + 1))
        self._set_state("running")
        self._timer.start()

    def stop(self, message=None, state="info", **kwargs):
        """message: khoá ngôn ngữ của thông báo (kèm tham số kwargs); state = info / ok / error"""
        if self.state == "idle":
            return
        self._timer.stop()
        self._segment = None
        self._set_state("idle")
        self.refresh_program()
        if message:
            self._show_status(message, state, **kwargs)
            if self._from_program or state == "error":
                (self.log.warning if state == "error" else self.log.info)(tr(message, **kwargs))
        self.restore_robot_pose()

    def restore_robot_pose(self):
        """Hết lượt mô phỏng trong lúc đang kết nối robot thật: khung 3D về đúng tư thế robot (robot không di chuyển)"""
        if not self._sim_preview:
            return
        self._sim_preview = False
        pose = robot_link().robot_pose()
        if pose is not None and pose != self.joint_values:
            self._set_external(pose)
            self._show_status("program.status.sim_restored", "info")
            self.log.info(tr("log.program.sim_restored"))

    def _finish(self):
        elapsed = time.monotonic() - self._run_started
        if self._from_program:
            self.stop("program.status.done", "ok", t=elapsed)
        else:
            self.stop("program.status.reached", "ok", name=self.point_name(self._run_cmds[0]['point']))

    def _tick(self):
        if self._segment is None:
            if self._run_index >= len(self._run_cmds):
                if self._from_program and self.chk_loop.isChecked() and not self._step_mode:
                    self._run_index = 0
                else:
                    self._finish()
                    return
            if not self._plan_command(self._run_index):
                return
        result = self._advance_segment()
        if result == "error" or self.state == "idle":     # Lỗi MoveL hoặc dừng do va chạm
            return
        if result == "done":
            self._segment = None
            self._run_index += 1
            if self._step_mode:
                if self._run_index >= len(self._run_cmds):
                    self._finish()
                else:
                    self.pause()
                    self._show_status("program.status.step_done", "ok", i=self._run_index)

    def _plan_command(self, i):
        cmd = self._run_cmds[i]
        if cmd["type"] == "Wait":
            return self._plan_wait(i, cmd)
        point = self.point_by_id(cmd["point"])
        if point is None:
            self.stop("program.status.point_gone", "error", i=i + 1)
            return False
        ratio = max(cmd["speed"] / 100 * self.speed_ratio, 0.01)
        q0, q1 = dict(self.joint_values), point["q"]
        if cmd["type"] == "MoveJ":
            motion = load_motion_limits(path=robot_link().config_path)
            path = synchronized_trajectory(q0, q1, max_speed=MOVEJ_SPEED * ratio, dt=TICK_MS / 1000,
                                          rail_speed=MOVEJ_RAIL_SPEED * ratio,
                                          max_acc=motion["max_acc_deg"], rail_acc=motion["max_acc_mm"])
            self._segment = {"kind": "J", "path": path, "q0": dict(q0), "t": 0.0, "ratio0": self.speed_ratio}
        else:
            T0, T1 = self.kinematics.tcp_pose(q0), self.kinematics.tcp_pose(q1)
            dp = T1[:3, 3] - T0[:3, 3]
            rvec = rotation_error(T0[:3, :3], T1[:3, :3])    # R1 = Rot(rvec) · R0
            # Thời gian theo quãng đường thẳng và góc xoay; quỹ đạo bậc 5 có vận tốc đỉnh = 1.875 × trung bình
            duration = max(1.875 * np.linalg.norm(dp) / (MOVEL_SPEED * ratio),
                           1.875 * math.degrees(np.linalg.norm(rvec)) / (MOVEL_ROT_SPEED * ratio), TICK_MS / 1000)
            steps = max(1, math.ceil(duration * 1000 / TICK_MS))
            self._segment = {"kind": "L", "p0": T0[:3, 3].copy(), "dp": dp, "R0": T0[:3, :3].copy(),
                             "rvec": rvec, "T1": T1, "steps": steps, "t": 0.0, "ratio0": self.speed_ratio}
        if self._from_program:
            self.refresh_program(select=i)
            self._show_status("program.status.running", "warn", i=i + 1, n=len(self._run_cmds), type=cmd['type'],
                              name=point['name'])
            self.log.info(tr("log.program.cmd", i=i + 1, type=cmd["type"], name=point["name"], pct=round(ratio * 100)))
        else:
            self._show_status("program.status.going", "warn", name=point['name'])
            self.log.info(tr("log.program.goto", name=point["name"]))
        return True

    def _plan_wait(self, i, cmd):
        t = wait_time(cmd)
        self._segment = {"kind": "W", "time": t, "left": t, "last": time.monotonic(), "shown": None}
        if self._from_program:
            self.refresh_program(select=i)
        self.log.info(tr("log.program.cmd_wait", i=i + 1, t=t))
        return True

    def _advance_wait(self, seg):
        """Chờ theo thời gian thực (không phụ thuộc % tốc độ); dòng trạng thái đếm ngược mỗi 0,1 s"""
        now = time.monotonic()
        seg["left"] -= now - seg["last"]
        seg["last"] = now
        if seg["left"] <= 0:
            return "done"
        shown = math.ceil(seg["left"] * 10)
        if shown != seg["shown"]:
            seg["shown"] = shown
            self._show_status("program.status.waiting", "warn", i=self._run_index + 1, n=len(self._run_cmds),
                              t=seg["time"], left=shown / 10)
        return "running"

    def _due_ticks(self, seg):
        """Số bước quỹ đạo (mỗi bước TICK_MS, có phần lẻ) đến hạn theo thời gian thực kể từ lần trước (tối đa
        MAX_CATCHUP_TICKS), nhân tỉ lệ % tốc độ chung hiện tại / lúc bắt đầu lệnh: kéo thanh % ở sidebar khi chương
        trình đang chạy thì lệnh đang chạy nhanh / chậm lại ngay, không chờ sang lệnh sau"""
        now = time.monotonic()
        last = seg.get("clock")
        seg["clock"] = now
        f = self.speed_ratio / seg.get("ratio0", self.speed_ratio)
        if last is None:
            return f
        return min((now - last) * 1000 / TICK_MS, MAX_CATCHUP_TICKS) * f

    @staticmethod
    def _path_at(seg, t):
        """Tư thế MoveJ tại bước t (có phần lẻ) trên quỹ đạo đã lấy mẫu mỗi TICK_MS – nội suy giữa 2 mẫu liền nhau
        (chạy chậm hơn lúc lập quỹ đạo vẫn mượt, không đứng chờ rồi nhảy từng mẫu)"""
        path = seg["path"]
        i = int(t)
        if i >= len(path):
            return dict(path[-1])
        a = seg["q0"] if i == 0 else path[i - 1]
        b, u = path[i], t - i
        return {k: a[k] + (b[k] - a[k]) * u for k in b}

    def _advance_segment(self):
        seg = self._segment
        if seg["kind"] == "W":
            return self._advance_wait(seg)
        adv = self._due_ticks(seg)
        end = len(seg["path"]) if seg["kind"] == "J" else seg["steps"]
        seg["t"] = min(seg["t"] + adv, end)
        if seg["kind"] == "J":
            if not seg["path"]:
                return "done"
            self.set_joints(self._path_at(seg, seg["t"]))
            return "done" if seg["t"] >= end else "running"

        s = smoothstep5(seg["t"] / seg["steps"])
        T = np.eye(4)
        T[:3, :3] = axis_angle_matrix(s * seg["rvec"]) @ seg["R0"]
        T[:3, 3] = seg["p0"] + s * seg["dp"]
        q, pos_err, rot_err = self.kinematics.jog_step(self.joint_values, T,
                                                         max_joint_step_deg=3.0 * max(1, math.ceil(adv)))
        self.set_joints(q)
        if pos_err > MOVEL_MAX_DEV_MM or rot_err > MOVEL_MAX_DEV_DEG:
            self.stop("program.status.movel_fail", "error", i=self._run_index + 1, pos=pos_err, rot=rot_err)
            return "error"
        if seg["t"] < seg["steps"]:
            return "running"
        # Bước cuối: tinh chỉnh để TCP trùng khít điểm đích
        for _ in range(10):
            q, pos_err, rot_err = self.kinematics.jog_step(self.joint_values, seg["T1"], max_joint_step_deg=3.0)
            self.joint_values.update(q)
            if pos_err < 0.05 and rot_err < 0.05:
                break
        self.update_robot_posture()
        return "done"
