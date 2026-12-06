import sys
from PyQt5.QtWidgets import (QApplication, QMainWindow, QVBoxLayout, QHBoxLayout,
                             QWidget, QLabel, QPushButton, QFrame, QStackedWidget, QSlider, QMessageBox)
# Thêm thư viện QDateTime để lấy thời gian thực
from PyQt5.QtCore import Qt, QTimer, QDateTime, QPoint, QFileSystemWatcher
from PyQt5.QtGui import QIcon, QKeySequence
from PyQt5.QtWidgets import QShortcut
# Import các trang giao diện độc lập
from ui.pages.home_page import HomePage
from ui.pages.program_page import ProgramPage, MOVEJ_SPEED, MOVEJ_RAIL_SPEED, MOVEL_SPEED, MOVEL_ROT_SPEED
from ui.pages.move_page import MovePage, JOINT_SPEED_DEG, LINEAR_SPEED_MM
from ui.pages.setting_page import SettingPage, confirm
from core.app_paths import resource_path
from core.user_settings import load_speed_percent, save_speed_percent
from core.app_logger import log_manager, get_logger, install_excepthook
from core.i18n import tr, language_manager, joint_name
from core.theme import theme_manager, set_role, set_state
from hardware.robot_link import robot_link
from hardware.motor_config import RAIL_CALIB_MIN_MM, RAIL_RATIO_MAX_CHANGE, rail_ratio_from_measure
from kinematics.collision import collision_guard, describe
from kinematics.control_robot import get_kinematics, sync_dh_table
from kinematics.robot_model import DH_TABLE_FILE, ROBOT_CONFIG_FILE, load_robot_config
from ui.widgets.sidebar import NavButton, PlayButton

SPEED_LOG_DELAY_MS = 600   # Kéo thanh trượt tốc độ -> chỉ ghi log giá trị cuối sau khi dừng kéo
AUTO_CONNECT_DELAY_MS = 1500   # Tự kết nối robot thật sau khi giao diện đã hiện xong

def fmt_speed(v):
    """Tốc độ gọn cho thanh bên: 1 chữ số thập phân khi nhỏ hơn 10"""
    return f"{v:.1f}" if v < 9.95 else f"{v:.0f}"
# Nút điều hướng: (thuộc tính, icon vẽ trong sidebar.py, khoá ngôn ngữ)
NAV_ITEMS = [("btn_home", "home", "nav.home"), ("btn_program", "program", "nav.program"),
             ("btn_setting", "setting", "nav.setting"), ("btn_move", "move", "nav.move")]

class RobotStudioApp(QMainWindow):
    def __init__(self):
        super().__init__()
        self.log = get_logger("App")
        # Bảng DH đi theo robot_config.xml: đổi cấu hình robot thì lập lại config/dh_table.xml trước khi các trang tạo
        # bộ động học (giới hạn khớp, mô hình 3D, va chạm vốn đọc thẳng robot_config.xml)
        self.dh_sync = sync_dh_table()
        # Áp theme đã lưu trước khi dựng giao diện (đổi sau đó thì áp lại cho toàn cửa sổ)
        theme_manager().apply()
        self.resize(1450, 850)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        self.setWindowIcon(QIcon(resource_path('assets/logo.ico')))
        # 1. ROOT LAYOUT (Bố cục dọc bao trùm toàn bộ màn hình)
        self.root_layout = QVBoxLayout(central_widget)
        self.root_layout.setContentsMargins(0, 0, 0, 0)
        self.root_layout.setSpacing(0)

        # 2. KHỞI TẠO THANH TRẠNG THÁI TRÊN CÙNG (Chứa đồng hồ)
        self.setup_top_status_bar()

        # 3. MAIN LAYOUT (Bố cục ngang chứa Sidebar và Khung nội dung)
        main_layout = QHBoxLayout()
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)
        self.root_layout.addLayout(main_layout)

        self.sidebar = self.setup_left_sidebar()
        main_layout.addWidget(self.sidebar)

        self.stacked_widget = QStackedWidget()
        main_layout.addWidget(self.stacked_widget, stretch=1)

        # Khởi tạo các trang có sẵn
        self.page_home = HomePage()
        self.page_home.set_speed(100, JOINT_SPEED_DEG, LINEAR_SPEED_MM)
        self.page_move = MovePage()

        self.page_program = ProgramPage()
        self.page_program.run_state_changed.connect(self.on_program_state_changed)
        # Cập nhật điểm: Program (điểm Pn) hoặc Setting (điểm Home) -> Move (di chuyển robot)
        #   -> OK / CANCEL -> quay lại trang đã mở
        self._teach = None          # ("point", id điểm) hoặc ("home", None) khi đang cập nhật
        self.page_program.teach_point_requested.connect(self.on_teach_point)
        self.page_move.teach_confirmed.connect(self.on_teach_ok)
        self.page_move.teach_cancelled.connect(self.on_teach_cancel)

        # Trang Cài đặt: đổi ngôn ngữ, giao diện (theme) và màu chủ đạo
        self.page_setting = SettingPage()
        self.page_setting.teach_home_requested.connect(self.on_teach_home)
        self.page_setting.zero_calib_requested.connect(self.on_zero_calib)
        self.page_setting.rail_ratio_calib_requested.connect(self.on_rail_ratio_calib)
        # Hiệu chỉnh góc 0: encoder đọc được (không cấp lực) -> mô hình 3D các trang chạy theo robot thật
        self.page_setting.calib_pose.connect(self.on_calib_pose)

        # Kết nối robot thật (chọn ở trang Setting): đồng bộ tư thế, dừng chương trình khi đổi chế độ / mất kết nối
        self.link = robot_link()
        self.link.state_changed.connect(self.on_link_state)
        self.link.actual_pose.connect(self.on_actual_pose)
        self.link.lost.connect(self.on_link_lost)

        # Nhúng tất cả 4 trang vào hệ thống xếp lớp
        self.stacked_widget.addWidget(self.page_home)
        self.stacked_widget.addWidget(self.page_move)
        self.stacked_widget.addWidget(self.page_program)
        self.stacked_widget.addWidget(self.page_setting)
        self.page_keys = {self.page_home: "nav.home", self.page_move: "nav.move",
                          self.page_program: "nav.program", self.page_setting: "nav.setting"}

        # % tốc độ lần trước (các trang đã dựng xong mới nhận được giá trị); không ghi log "đổi tốc độ" lúc mở
        saved_pct = load_speed_percent(self.speed_slider.minimum(), self.speed_slider.maximum())
        self._logged_speed = saved_pct
        self.speed_slider.setValue(saved_pct)

        # Đổi ngôn ngữ -> đặt lại chữ của cửa sổ chính (mỗi trang tự đặt lại chữ của mình)
        language_manager().language_changed.connect(self.retranslate_ui)
        self.retranslate_ui()

        # Fix lỗi trắng 3D và chuyển về Home
        self.stacked_widget.setCurrentWidget(self.page_move)
        QTimer.singleShot(100, lambda: self.switch_tab(self.page_home, self.btn_home))

        manager = log_manager()
        if manager.file_handler:
            self.log.info(tr("log.app.start_file", path=manager.current_file()))
        else:
            self.log.info(tr("log.app.start_nofile"))
        self._log_startup_info()
        self._log_dh_table()
        # Đã bật "Tự kết nối khi mở phần mềm" (trang Setting -> Robot thật): kết nối khi giao diện đã hiện xong
        QTimer.singleShot(AUTO_CONNECT_DELAY_MS, self.page_setting.auto_connect)

    def _log_startup_info(self):
        """Ghi môi trường chạy và các cài đặt đang dùng lúc mở (đọc lại từ lần trước) – để đối chiếu khi xem log"""
        import platform
        from PyQt5.QtCore import QT_VERSION_STR, PYQT_VERSION_STR
        import pyvista
        from vtkmodules.vtkCommonCore import vtkVersion
        screen = QApplication.primaryScreen()
        size = screen.size() if screen else None
        self.log.info(tr("log.app.env", py=platform.python_version(), qt=QT_VERSION_STR, pyqt=PYQT_VERSION_STR,
                         pv=pyvista.__version__, vtk=vtkVersion.GetVTKVersion(), os=platform.platform(),
                         screen=f"{size.width()}×{size.height()}" if size else "-",
                         scale=round((screen.devicePixelRatio() if screen else 1.0) * 100),
                         build=tr("log.app.build_frozen" if getattr(sys, "frozen", False) else "log.app.build_source")))
        from kinematics.joint_limits import joint_limits
        from ui.pages.setting_page import RAIL_IK_TEXT
        from core.user_settings import load_serial_settings, load_auto_connect
        from hardware.motor_config import load_motion_limits, CONTROL_MODE_TEXT
        from hardware.robot_link import DEFAULT_BAUD
        on_off = lambda on: tr("common.on") if on else tr("common.off")
        guard, limits = collision_guard(), joint_limits()
        coll = tr("log.app.coll_on", mm=guard.margin, floor=on_off(guard.floor_enabled)) if guard.enabled else tr("common.off")
        lo, hi = limits.rail
        self.log.info(tr("log.app.settings", lang=language_manager().language_name(), theme=theme_manager().theme_id,
                         speed=self.speed_slider.value(), coll=coll, lo=lo, hi=hi,
                         rail_ik=tr(RAIL_IK_TEXT.get(limits.rail_mode, "settings.rail_ik_free"))))
        mode, _, _ = self.link.control_mode()
        gains = self.link.mit_gains()
        mit_summary = ", ".join(f"{joint_name(k)} {kp:g}/{kd:g}" for k, (kp, kd) in gains.items())
        motion = load_motion_limits(path=self.link.config_path)
        port, baud = load_serial_settings(DEFAULT_BAUD)
        self.log.info(tr("log.app.robot_settings", port=port or "-", baud=baud, auto=on_off(load_auto_connect()),
                         mode=tr(CONTROL_MODE_TEXT.get(mode, "settings.motor_mode_csp")),
                         mit=tr("log.app.mit_gains", gains=mit_summary) if mode == "mit" else "",
                         loc_kp=motion["loc_kp"], delay=motion["target_delay_s"] * 1000,
                         hold=self._release_hold_text(motion["release_hold_pct"])))

    @staticmethod
    def _release_hold_text(values):
        """Lực giữ khi thả từng khớp cho nhật ký: mọi khớp bằng nhau -> "20%", khác nhau -> "J1 20%, J2 30%, ..." """
        if len(set(values.values())) <= 1:
            return f"{next(iter(values.values()), 0.0):g}%"
        return ", ".join(f"{joint_name(k)} {v:g}%" for k, v in sorted(values.items()))

    def _log_dh_table(self):
        """Báo bảng DH của động học thuận: tự lập lại theo robot_config.xml hay giữ bảng trong file (bảng sửa tay lệch
        mô hình CAD -> cảnh báo); theo dõi robot_config.xml để báo khi file đổi lúc phần mềm đang chạy"""
        kin = get_kinematics()
        sync = self.dh_sync
        action = sync["action"]
        mm, deg = sync["mismatch"] or (0.0, 0.0)
        if action == "created":
            self.log.info(tr("log.app.dh_created", path=DH_TABLE_FILE))
        elif action == "updated":
            self.log.info(tr("log.app.dh_updated", path=DH_TABLE_FILE, mm=mm, deg=deg, backup=sync["backup"]))
        elif action == "rebuilt":
            self.log.warning(tr("log.app.dh_rebuilt", path=DH_TABLE_FILE, err=sync["error"], backup=sync["backup"]))
        elif action == "write_failed":
            self.log.warning(tr("log.app.dh_write_fail", path=DH_TABLE_FILE, err=sync["error"]))
        if kin.dh_source == "file" and not kin.dh_matches_cad:
            self.log.warning(tr("log.app.dh_mismatch", path=DH_TABLE_FILE, mm=kin.dh_mismatch[0], deg=kin.dh_mismatch[1]))
        elif action in ("ok", "stamped"):
            self.log.info(tr("log.app.dh_file", path=DH_TABLE_FILE))
        self._config_path = resource_path(ROBOT_CONFIG_FILE)
        self._config_warned = None
        self._config_watcher = QFileSystemWatcher([self._config_path], self)
        self._config_watcher.fileChanged.connect(lambda _: QTimer.singleShot(300, self._on_robot_config_changed))

    def _on_robot_config_changed(self):
        """robot_config.xml đổi khi phần mềm đang chạy: các trang đã dựng theo cấu hình cũ -> báo khởi động lại
        (lần mở sau bảng DH, giới hạn khớp, mô hình 3D và va chạm tự theo cấu hình mới)"""
        if self._config_path not in self._config_watcher.files():
            self._config_watcher.addPath(self._config_path)      # Trình soạn thảo lưu bằng cách thay file
        current = load_robot_config.__wrapped__()
        if current != load_robot_config() and current != self._config_warned:
            self._config_warned = current
            self.log.warning(tr("log.app.config_changed", path=ROBOT_CONFIG_FILE))

    @property
    def page_names(self):
        """{trang: tên trang theo ngôn ngữ đang chọn} (giữ tên thuộc tính cũ)"""
        return {page: tr(key) for page, key in self.page_keys.items()}

    def retranslate_ui(self, *_):
        self.setWindowTitle(tr("app.title"))
        for attr, _, key in NAV_ITEMS:
            getattr(self, attr).setText(tr(key))
        self.lbl_speed_caption.setText(tr("sidebar.speed"))
        self.btn_play.setToolTip(tr("sidebar.play_tooltip"))
        self.btn_speed_pct.setToolTip(tr("sidebar.speed_tooltip"))
        self.update_speed_label()
        self.on_link_state(self.link.state)
        self.btn_unlock.setText(tr("safety.btn_unlock"))
        self.btn_unlock.setToolTip(tr("safety.tip_unlock"))
        self.btn_torque_off.setText(tr("safety.btn_torque_off"))
        self.btn_torque_off.setToolTip(tr("safety.tip_torque_off"))
        self.btn_estop.setText(tr("safety.btn_estop"))
        self.btn_estop.setToolTip(tr("safety.tip_estop"))
        self.on_collision_lock(collision_guard().locked)
        if self.page_move.teach_active and not (self._teach and self._teach[0] in ("zero", "ratio")):
            self.page_move.begin_teach(tr("move.teach_title", name=self._teach_name()))

    def setup_top_status_bar(self):
        """Hàm dựng thanh trạng thái hiển thị thời gian ở trên cùng"""
        top_bar = set_role(QFrame(), "topBar")
        top_bar.setFixedHeight(40) # Độ cao của thanh trên cùng

        layout = QHBoxLayout(top_bar)
        layout.setContentsMargins(15, 0, 20, 0)

        # Nhãn chế độ chạy: MÔ PHỎNG / ĐANG KẾT NỐI / ROBOT THẬT (luôn nhìn thấy ở mọi trang)
        self.lbl_mode = set_role(QLabel(), "modeBadge")
        self.lbl_mode.setFixedHeight(24)
        layout.addWidget(self.lbl_mode, alignment=Qt.AlignVCenter)

        # Cảnh báo va chạm (hiện khi robot bị khóa): mô tả va chạm + nút Mở khóa, thấy được ở mọi trang
        self.collision_bar = set_role(QFrame(), "collisionBar")
        bar_layout = QHBoxLayout(self.collision_bar)
        bar_layout.setContentsMargins(12, 2, 4, 2)
        bar_layout.setSpacing(10)
        self.lbl_collision = set_role(QLabel(), "collisionText")
        self.btn_unlock = set_role(QPushButton(), "unlockBtn")
        self.btn_unlock.setCursor(Qt.PointingHandCursor)
        self.btn_unlock.clicked.connect(collision_guard().unlock)
        # Đang giữ vị trí trên robot thật (vd. quá nhiệt): cho phép ngắt lực ngay từ thanh cảnh báo
        self.btn_torque_off = set_role(QPushButton(), "unlockBtn")
        self.btn_torque_off.setCursor(Qt.PointingHandCursor)
        self.btn_torque_off.clicked.connect(self.on_torque_off)
        bar_layout.addWidget(self.lbl_collision)
        bar_layout.addWidget(self.btn_torque_off)
        bar_layout.addWidget(self.btn_unlock)
        self.collision_bar.hide()
        layout.addSpacing(10)
        layout.addWidget(self.collision_bar, alignment=Qt.AlignVCenter)
        collision_guard().lock_changed.connect(self.on_collision_lock)
        collision_guard().prepare_async()       # Dựng hình học va chạm ở nền (~2 s) ngay khi mở phần mềm

        # Đẩy phần thời gian sang góc phải cùng
        layout.addStretch()

        # Nút DỪNG KHẨN CẤP (phím Esc): dừng mọi chuyển động, robot thật giữ vị trí, khóa tới khi Mở khóa
        self.btn_estop = set_role(QPushButton(), "estopBtn")
        self.btn_estop.setCursor(Qt.PointingHandCursor)
        self.btn_estop.setFixedHeight(28)
        self.btn_estop.clicked.connect(self.on_emergency_stop)
        layout.addWidget(self.btn_estop, alignment=Qt.AlignVCenter)
        layout.addSpacing(16)
        self.estop_shortcut = QShortcut(QKeySequence(Qt.Key_Escape), self)
        self.estop_shortcut.activated.connect(self.on_emergency_stop)

        # Nhãn hiển thị thời gian (màu theo theme)
        self.lbl_time = set_role(QLabel(), "clock")
        layout.addWidget(self.lbl_time)

        self.root_layout.addWidget(top_bar)

        # Khởi tạo Timer để cập nhật đồng hồ mỗi giây (1000 ms)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_time)
        self.timer.start(1000)
        self.update_time() # Gọi ngay 1 lần lúc khởi động để không bị trống

    def update_time(self):
        """Cập nhật chuỗi thời gian hiển thị"""
        # Định dạng chuẩn: Năm-Tháng-Ngày Giờ:Phút:Giây AM/PM
        current_time_str = QDateTime.currentDateTime().toString("yyyy-MM-dd hh:mm:ss AP")
        self.lbl_time.setText(current_time_str)

    def setup_left_sidebar(self):
        sidebar = set_role(QWidget(), "sidebar")
        sidebar.setAttribute(Qt.WA_StyledBackground, True)
        sidebar.setFixedWidth(84)

        layout = QVBoxLayout(sidebar)
        layout.setContentsMargins(8, 14, 8, 16)
        layout.setSpacing(8)

        # 4 nút điều hướng (icon vẽ bằng nét, xem sidebar.py); chữ đặt trong retranslate_ui
        for attr, icon_kind, _ in NAV_ITEMS:
            setattr(self, attr, NavButton(icon_kind))
        self.nav_buttons = [self.btn_home, self.btn_program, self.btn_setting, self.btn_move]
        # Đổi theme / màu chủ đạo -> vẽ lại các nút tự vẽ
        theme_manager().theme_changed.connect(lambda: [b.update() for b in self.nav_buttons + [self.btn_play]])

        # LIÊN KẾT NÚT BẤM VỚI CÁC TRANG TƯƠNG ỨNG
        self.btn_home.clicked.connect(lambda: self.switch_tab(self.page_home, self.btn_home))
        self.btn_move.clicked.connect(lambda: self.switch_tab(self.page_move, self.btn_move))
        self.btn_program.clicked.connect(lambda: self.switch_tab(self.page_program, self.btn_program))
        self.btn_setting.clicked.connect(lambda: self.switch_tab(self.page_setting, self.btn_setting))

        for btn in self.nav_buttons:
            layout.addWidget(btn, alignment=Qt.AlignHCenter)

        layout.addStretch()

        # Khối tốc độ: chữ "Tốc độ", % (nhấn để hiện thanh trượt nổi) và tốc độ thực
        speed_box = set_role(QFrame(), "speedBox")
        speed_layout = QVBoxLayout(speed_box)
        speed_layout.setContentsMargins(4, 8, 4, 8)
        speed_layout.setSpacing(0)
        self.lbl_speed_caption = set_role(QLabel(), "sidebarSmall")
        self.lbl_speed_caption.setAlignment(Qt.AlignCenter)
        self.btn_speed_pct = set_role(QPushButton("100%"), "speedPct")
        self.btn_speed_pct.setCursor(Qt.PointingHandCursor)
        self.btn_speed_pct.clicked.connect(self.show_speed_popup)
        self.setup_speed_popup()
        # Tốc độ tối đa thật của thao tác trên trang đang mở (đổi theo % và theo trang): khớp quay °/s, ray / TCP mm/s
        self.lbl_speed_val = lbl_speed_val = set_role(QLabel(), "sidebarSmall")
        lbl_speed_val.setAlignment(Qt.AlignCenter)
        speed_layout.addWidget(self.lbl_speed_caption)
        speed_layout.addWidget(self.btn_speed_pct)
        speed_layout.addWidget(lbl_speed_val)

        # Nút tròn: chạy / tạm dừng chương trình ở trang Program
        self.btn_play = PlayButton()
        self.btn_play.clicked.connect(self.on_play_clicked)

        layout.addWidget(speed_box)
        layout.addSpacing(6)
        layout.addWidget(self.btn_play, alignment=Qt.AlignHCenter)

        return sidebar

    def setup_speed_popup(self):
        """Khung nổi chứa thanh trượt tốc độ (%), tự ẩn khi bấm ra ngoài"""
        self.speed_popup = QWidget(self, Qt.Popup | Qt.FramelessWindowHint)
        self.speed_popup.setAttribute(Qt.WA_TranslucentBackground)
        outer = QVBoxLayout(self.speed_popup)
        outer.setContentsMargins(0, 0, 0, 0)

        frame = set_role(QFrame(), "speedPopup")
        inner = QHBoxLayout(frame)
        inner.setContentsMargins(20, 12, 20, 12)

        # Thanh trượt tốc độ (%) -> quyết định tốc độ Auto và nút ◄ ► ở trang Move
        self.speed_slider = set_role(QSlider(Qt.Horizontal), "speedSlider")
        self.speed_slider.setRange(1, 100)
        self.speed_slider.setValue(100)
        self.speed_slider.setFixedWidth(330)
        self.speed_slider.valueChanged.connect(self.on_speed_changed)
        inner.addWidget(self.speed_slider)
        self._logged_speed = 100
        self._speed_log_timer = QTimer(self)
        self._speed_log_timer.setSingleShot(True)
        self._speed_log_timer.setInterval(SPEED_LOG_DELAY_MS)
        self._speed_log_timer.timeout.connect(self.log_speed)
        outer.addWidget(frame)
        self.speed_popup.adjustSize()

    def show_speed_popup(self):
        btn = self.btn_speed_pct
        pos = btn.mapToGlobal(QPoint(btn.width() + 20, (btn.height() - self.speed_popup.height()) // 2))
        self.speed_popup.move(pos)
        self.speed_popup.show()
        self.speed_slider.setFocus()

    def on_speed_changed(self, pct):
        self.btn_speed_pct.setText(f"{pct}%")
        self.page_move.set_speed_percent(pct)
        self.page_program.set_speed_percent(pct)
        self.page_home.set_speed(pct, JOINT_SPEED_DEG * pct / 100, LINEAR_SPEED_MM * pct / 100)
        self.update_speed_label()
        save_speed_percent(pct)            # Lần mở sau giữ đúng % này
        self._speed_log_timer.start()

    def update_speed_label(self):
        """Hai con số dưới ô %: tốc độ tối đa thật của thao tác trên trang đang mở – trang Program: MoveJ / MoveL;
        trang khác: điều khiển tay (◄ ►, Auto, Home, Step, mũi tên toạ độ). Chú thích liệt kê đủ từng thao tác"""
        if not hasattr(self, "speed_slider"):
            return
        r = self.speed_slider.value() / 100
        if getattr(self, "stacked_widget", None) is not None and self.stacked_widget.currentWidget() is self.page_program:
            deg, mm = MOVEJ_SPEED * r, MOVEL_SPEED * r
        else:
            deg, mm = JOINT_SPEED_DEG * r, LINEAR_SPEED_MM * r
        self.lbl_speed_val.setText(f"{fmt_speed(deg)} °/s\n{fmt_speed(mm)} mm/s")
        self.lbl_speed_val.setToolTip(tr("sidebar.speed_detail", pct=self.speed_slider.value(),
                                         joint=fmt_speed(JOINT_SPEED_DEG * r), linear=fmt_speed(LINEAR_SPEED_MM * r),
                                         movej=fmt_speed(MOVEJ_SPEED * r), movej_rail=fmt_speed(MOVEJ_RAIL_SPEED * r),
                                         movel=fmt_speed(MOVEL_SPEED * r), movel_rot=fmt_speed(MOVEL_ROT_SPEED * r)))

    def log_speed(self):
        pct = self.speed_slider.value()
        if pct != self._logged_speed:
            self.log.info(tr("log.app.speed", old=self._logged_speed, new=pct, deg=fmt_speed(JOINT_SPEED_DEG * pct / 100),
                             mm=fmt_speed(LINEAR_SPEED_MM * pct / 100)))
            self._logged_speed = pct

    def switch_tab(self, page, clicked_btn):
        if page is not None:
            # ==========================================
            # ĐỒNG BỘ 3D TỪ MOVE SANG HOME (CHỈ LẤY GÓC KHỚP)
            # ==========================================
            current = self.stacked_widget.currentWidget()
            if page is not current and getattr(self, '_active_nav_btn', None) is not None:
                self.log.info(tr("log.app.switch_page", page=tr(self.page_keys.get(page, "nav.home"))))
            # Rời trang Move khi đang cập nhật điểm / hiệu chỉnh mốc 0 (không bấm OK) = huỷ
            if page is not self.page_move and self.page_move.teach_active:
                if self._teach and self._teach[0] == "zero":
                    self._end_zero_calib()
                elif self._teach and self._teach[0] == "ratio":
                    self.page_move.end_ratio_calib()
                else:
                    self.page_move.end_teach()
                self.log.info(tr("log.app.teach_cancel_switch", name=self._teach_name()))
            # Rời trang Program: tạm dừng chương trình đang chạy và trả tư thế robot về trang Move
            if current is self.page_program and page is not self.page_program:
                self.page_program.pause()
                # Đang kết nối robot thật: trang Move luôn nhận ĐÚNG tư thế robot thật (không phải tư thế mô phỏng
                # của trang Program, vì trang Move sẽ gửi tư thế của nó xuống robot)
                if self.link.is_real:
                    self.page_move.set_external_joints(self.link.robot_pose())
                else:
                    self.page_move.set_external_joints(self.page_program.joint_values)
            if page is self.page_program:
                self.page_program.sync_joints(self.page_move.joint_values)
            if page == self.page_home:
                # Truyền tọa độ các khớp hiện tại từ Move qua Home
                # và ép góc nhìn Camera về mặc định (chính diện) thay vì copy từ trang Move
                self.page_home.sync_3d_state(self.page_move.joint_values, reset_camera=True)
                self.page_home.set_program_info(len(self.page_program.points), len(self.page_program.commands))

            self.stacked_widget.setCurrentWidget(page)
            self.update_speed_label()

        # Đánh dấu nút đang chọn (chỉ vẽ lại nút thay đổi trạng thái)
        if getattr(self, '_active_nav_btn', None) is clicked_btn:
            return
        self._active_nav_btn = clicked_btn
        for btn in self.nav_buttons:
            btn.set_active(btn is clicked_btn)

    def _teach_name(self):
        """Tên điểm đang cập nhật: Pn (trang Program) hoặc Home (trang Setting)"""
        if self._teach and self._teach[0] == "home":
            return "Home"
        if self._teach and self._teach[0] == "zero":
            return tr("move.zero_name", joints=", ".join(joint_name(k) for k in sorted(self._teach[1])))
        if self._teach and self._teach[0] == "ratio":
            return tr("move.ratio_name")
        return self.page_program.point_name(self._teach[1]) if self._teach else ""

    def _begin_teach(self, kind, pid=None):
        self._teach = (kind, pid)
        name = self._teach_name()
        self.switch_tab(self.page_move, self.btn_move)
        self.page_move.begin_teach(tr("move.teach_title", name=name))
        self.log.info(tr("log.app.teach_start", name=name))

    def _teach_return(self):
        """Quay lại trang đã mở chế độ cập nhật"""
        if self._teach and self._teach[0] in ("home", "zero", "ratio"):
            self.switch_tab(self.page_setting, self.btn_setting)
        else:
            self.switch_tab(self.page_program, self.btn_program)

    def on_teach_point(self, pid):
        self._begin_teach("point", pid)

    def on_teach_home(self):
        self._begin_teach("home")

    def on_zero_calib(self, keys):
        """Đặt 0 ở trang Setting: sang trang Move hiệu chỉnh mốc 0 (robot thật đang giữ lực)"""
        if not self.link.begin_calib(keys):
            return
        self._teach = ("zero", list(keys))
        self.switch_tab(self.page_move, self.btn_move)
        self.page_move.begin_zero_calib(keys)

    def _end_zero_calib(self, save=False):
        if save:
            self.link.apply_zero()      # Lưu xong -> link tự kết thúc hiệu chỉnh (zero_saved / calib_changed)
        else:
            self.link.end_calib()
        self.page_move.end_zero_calib()

    def on_rail_ratio_calib(self):
        """Hiệu chỉnh tỉ số truyền ray ở trang Setting: ghi vị trí encoder ray làm điểm đầu, sang trang Move cho ray chạy
        một quãng, nhập quãng đo thật rồi bấm OK (robot thật đang chạy, đã kết nối bình thường)"""
        if not self.link.is_real or not self.link.last_feedback:
            return
        start, ratio = self.link.last_feedback[2], self.link.rail_mm_per_rev()
        self._teach = ("ratio", None)
        self.switch_tab(self.page_move, self.btn_move)
        self.page_move.begin_ratio_calib(start, ratio)
        self.log.info(tr("log.app.ratio_start", ratio=ratio, start=start))

    def _finish_ratio_calib(self):
        """OK ở chế độ hiệu chỉnh tỉ số truyền: kiểm tra số đo, hỏi lại, áp dụng (robot không chạy) và lưu"""
        shown, measured, moving = self.page_move.ratio_calib_values()
        old = self.page_move.ratio_calib["ratio"]
        if moving:
            self.page_move.show_ratio_calib_error(tr("move.ratio_err_moving"))
            return
        if shown < RAIL_CALIB_MIN_MM:
            self.page_move.show_ratio_calib_error(tr("move.ratio_err_short", d=shown, min=RAIL_CALIB_MIN_MM))
            return
        if measured <= 0:
            self.page_move.show_ratio_calib_error(tr("move.ratio_err_measured"))
            return
        new = rail_ratio_from_measure(old, shown, measured)
        change = new / old - 1.0
        self.log.info(tr("log.app.ratio_measure", shown=shown, measured=measured, new=new))
        if abs(change) > RAIL_RATIO_MAX_CHANGE:
            self.page_move.show_ratio_calib_error(tr("move.ratio_err_change", new=new, old=old, pct=change * 100,
                                                     lim=RAIL_RATIO_MAX_CHANGE * 100))
            return
        if not confirm(self, tr("settings.dlg_ratio_title"), tr("settings.dlg_ratio_text", old=old, new=new,
                                                                 pct=change * 100)):
            return
        err = self.link.apply_rail_ratio(new)
        if err:
            self.page_move.show_ratio_calib_error(tr(err[0], **err[1]))
            return
        self.page_move.end_ratio_calib()
        self._teach_return()

    def on_teach_ok(self):
        if self._teach and self._teach[0] == "zero":
            self._end_zero_calib(save=True)
            self._teach_return()
            return
        if self._teach and self._teach[0] == "ratio":
            self._finish_ratio_calib()
            return
        self.page_move.end_teach()
        if self._teach[0] == "home":
            self.page_setting.set_home_values(dict(self.page_move.joint_values))
        else:
            self.page_program.set_point_joints(self._teach[1], self.page_move.joint_values)
        self._teach_return()

    def on_teach_cancel(self):
        if self._teach and self._teach[0] == "zero":
            self._end_zero_calib()
            self.log.info(tr("log.app.teach_cancel", name=self._teach_name()))
            self._teach_return()
            return
        if self._teach and self._teach[0] == "ratio":
            self.page_move.end_ratio_calib()
            self.log.info(tr("log.app.teach_cancel", name=self._teach_name()))
            self._teach_return()
            return
        self.page_move.end_teach()
        self.log.info(tr("log.app.teach_cancel", name=self._teach_name()))
        self._teach_return()

    # =========================================================
    # CHẾ ĐỘ MÔ PHỎNG / ROBOT THẬT
    # =========================================================
    def on_link_state(self, state):
        if state == "real":
            text = tr("app.mode_real", port=self.link.port)
        else:
            text = tr("app.mode_connecting" if state == "connecting" else "app.mode_sim")
        self.lbl_mode.setText(text)
        set_state(self.lbl_mode, state)
        self.btn_torque_off.setVisible(state == "real" and collision_guard().locked)
        if state != "real" and self._teach and self._teach[0] == "ratio" and self.page_move.ratio_calib is not None:
            self.page_move.end_ratio_calib()        # Mất kết nối giữa lúc hiệu chỉnh tỉ số truyền ray -> huỷ
            self._teach_return()
        if state == "connecting":
            # Đổi chế độ khi chương trình đang chạy / tạm dừng -> dừng hẳn để không gửi nửa chừng xuống robot
            self.page_program.stop("program.status.stopped")
        self.page_program.refresh_target_status()

    def on_actual_pose(self, q):
        """Vừa kết nối: lấy vị trí thực tế của robot làm tư thế hiện tại ở mọi trang"""
        self.page_move.set_external_joints(q)
        self.page_program.sync_joints(q)
        self.page_home.sync_3d_state(q)

    def on_collision_lock(self, locked):
        """Khóa an toàn -> hiện thanh cảnh báo đỏ (va chạm: cặp khâu; dừng khẩn cấp / lệch bám / quá nhiệt: lý do)"""
        guard = collision_guard()
        if locked:
            if guard.hits:
                self.lbl_collision.setText(tr("safety.locked_banner", parts=describe(guard.hits)))
            else:
                self.lbl_collision.setText(tr("safety.stop_banner", reason=guard.lock_text()))
        self.btn_torque_off.setVisible(locked and self.link.is_real)
        self.collision_bar.setVisible(locked)

    def on_emergency_stop(self):
        """DỪNG KHẨN CẤP: dừng chương trình, Auto / Home / bước đang chạy; robot thật dừng tại chỗ, giữ lực"""
        if collision_guard().locked:        # Đang khoá sẵn: an toàn không ghi thêm dòng nào -> ghi lần bấm này
            self.log.warning(tr("log.app.estop_locked"))
        self.page_program.stop()
        self.page_move.stop_motion()
        self.link.emergency_stop()

    def on_torque_off(self):
        """Ngắt lực cả 7 động cơ (ngắt kết nối robot thật) – dùng khi động cơ quá nóng hoặc cần xoay tay"""
        self.log.warning(tr("log.app.torque_off"))
        self.link.disconnect_robot()
        self.btn_torque_off.hide()

    def on_calib_pose(self, q):
        """Đang hiệu chỉnh góc 0 (chưa kết nối, không cấp lực): mô hình 3D theo vị trí encoder"""
        if self.link.state != "sim":
            return
        pose = {**self.page_move.joint_values, **q}
        self.page_move.set_external_joints(pose)
        self.page_program.sync_joints(pose)
        self.page_home.sync_3d_state(pose)

    def on_link_lost(self, _reason):
        if self.page_program.state != "idle":
            self.page_program.stop("program.status.robot_lost", "error")

    def on_play_clicked(self):
        if self.stacked_widget.currentWidget() is not self.page_program:
            self.switch_tab(self.page_program, self.btn_program)
        self.page_program.toggle_run()

    def on_program_state_changed(self, state):
        self.btn_play.set_playing(state == "running")
        self.page_home.set_program_state(state)

    def _exit_notes(self, text):
        """Thêm vào nội dung hộp hỏi thoát: chương trình đang chạy sẽ dừng; trang Program còn điểm / lệnh (chưa Lưu thì mất)"""
        prog = self.page_program
        notes = []
        if getattr(prog, "state", "idle") != "idle":
            notes.append(tr("app.exit_note_running"))
        if prog.points or prog.commands:
            notes.append(tr("app.exit_note_program", np=len(prog.points), nc=len(prog.commands)))
        return "\n\n".join([text, "\n".join(notes)]) if notes else text

    def ask_exit_confirm(self):
        """Thoát khi đang mô phỏng: hỏi lại cho chắc (bấm nhầm nút X, Alt + F4). Mặc định / phím Esc = Huỷ.
        Trả về True nếu chọn Thoát"""
        box = QMessageBox(QMessageBox.Question, tr("app.dlg_exit_title"), self._exit_notes(tr("app.dlg_close_text")),
                          parent=self)
        quit_btn = box.addButton(tr("app.btn_exit"), QMessageBox.AcceptRole)
        cancel = box.addButton(tr("common.cancel"), QMessageBox.RejectRole)
        box.setDefaultButton(cancel)
        box.setEscapeButton(cancel)
        box.exec_()
        return box.clickedButton() is quit_btn

    def ask_exit_torque(self):
        """Thoát khi đang chạy robot thật: hỏi giữ lực hay ngắt lực động cơ (cũng là bước xác nhận thoát).
        Trả về "keep", "release" hoặc None (huỷ)"""
        box = QMessageBox(QMessageBox.Question, tr("app.dlg_exit_title"), self._exit_notes(tr("app.dlg_exit_text")),
                          parent=self)
        keep = box.addButton(tr("app.btn_exit_keep"), QMessageBox.AcceptRole)
        release = box.addButton(tr("app.btn_exit_release"), QMessageBox.DestructiveRole)
        box.addButton(tr("common.cancel"), QMessageBox.RejectRole)
        box.setDefaultButton(release)
        box.exec_()
        clicked = box.clickedButton()
        return "keep" if clicked is keep else "release" if clicked is release else None

    def closeEvent(self, event):
        # Luôn hỏi xác nhận trước khi thoát: robot thật -> hộp Giữ lực / Ngắt lực / Huỷ; mô phỏng -> hộp Thoát / Huỷ
        keep = False
        if self.link.is_real:
            choice = self.ask_exit_torque()
            if choice is None:                 # Huỷ: không thoát
                self.log.info(tr("log.app.close_cancel"))
                event.ignore()
                return
            keep = choice == "keep"
        elif not self.ask_exit_confirm():
            self.log.info(tr("log.app.close_cancel"))
            event.ignore()
            return
        self.page_program.stop()
        self.page_move.hold_log.finish()   # Ghi nốt thao tác nhấn giữ đang dở (nếu có)
        self.page_home.save_uptime()       # Cộng dồn thời gian hoạt động của lần mở này
        self.page_setting.stop_calib(wait=True)   # Đang đọc encoder để hiệu chỉnh -> đóng cổng COM
        # Đang chạy robot thật -> gửi STOP, chờ xác nhận rồi đóng cổng; chọn Giữ lực: giữ tại chỗ, không STOP
        self.link.disconnect_robot(wait=True, keep_torque=keep)
        self.log.info(tr("log.app.close"))
        log_manager().shutdown()
        # Giải phóng ngữ cảnh OpenGL của các khung 3D để thoát ứng dụng gọn gàng
        for page in (self.page_home, self.page_move, self.page_program):
            try: page.plotter.close()
            except Exception: pass
        super().closeEvent(event)

if __name__ == '__main__':
    app = QApplication(sys.argv)
    log_manager()            # Khởi tạo ghi log trước khi dựng giao diện
    install_excepthook()     # Lỗi không mong muốn -> ghi vào log thay vì làm sập ứng dụng
    window = RobotStudioApp()
    window.showMaximized()   # Mở là phóng to đầy màn hình (vẫn có thanh tiêu đề; bấm nút thu nhỏ cửa sổ -> 1450 × 850)
    sys.exit(app.exec_())
