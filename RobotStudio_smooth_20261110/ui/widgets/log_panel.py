import os
import html
from datetime import datetime
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QCheckBox,
                             QPlainTextEdit, QFileDialog, QComboBox, QSizePolicy)
from PyQt5.QtGui import QFont, QDesktopServices
from PyQt5.QtCore import Qt, QUrl
from core.app_logger import log_manager, get_logger
from core.i18n import tr, language_manager
from core.theme import theme_manager, color, set_role

# ==========================================
# KHUNG LOG (thẻ Nhật ký ở trang Home)
# ==========================================
LEVEL_TOKENS = {"INFO": "log_info", "WARNING": "log_warning", "ERROR": "log_error",
                "CRITICAL": "log_error", "DEBUG": "log_debug"}     # Màu từng mức log lấy theo theme
LEVEL_FILTERS = [("log.filter_all", 0), ("log.filter_warn", 1)]
MAX_LINES = 2000          # Giới hạn số dòng hiển thị để khung log luôn nhẹ

class LogPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.manager = log_manager()
        self.log = get_logger("Log")
        set_role(self, "cardInner")
        self.setAttribute(Qt.WA_StyledBackground, True)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        # Hàng 1: nơi lưu + bật/tắt ghi file
        row1 = QHBoxLayout()
        self.chk_file = QCheckBox()
        self.chk_file.setChecked(self.manager.file_enabled)
        self.chk_file.toggled.connect(self.on_toggle_file)
        self.lbl_saved_at = QLabel()
        self.lbl_path = set_role(QLabel(), "muted")
        self.lbl_path.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)   # Đường dẫn dài không làm giãn khung
        self.lbl_path.setTextInteractionFlags(Qt.TextSelectableByMouse)
        row1.addWidget(self.chk_file)
        row1.addWidget(self.lbl_saved_at)
        row1.addWidget(self.lbl_path, stretch=1)
        layout.addLayout(row1)

        # Hàng 2: các nút thao tác (chữ đặt trong retranslate_ui)
        row2 = QHBoxLayout()
        self.action_buttons = []
        for key, slot in (("log.btn_choose", self.choose_folder), ("log.btn_open", self.open_folder),
                          ("log.btn_export", self.export_log), ("log.btn_clear", self.clear_view)):
            btn = set_role(QPushButton(), "accentOutlineSm")
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(slot)
            row2.addWidget(btn)
            self.action_buttons.append((btn, key))
        row2.addStretch()
        self.lbl_show = QLabel()
        row2.addWidget(self.lbl_show)
        self.cmb_filter = QComboBox()
        for _ in LEVEL_FILTERS:
            self.cmb_filter.addItem("")
        self.cmb_filter.currentIndexChanged.connect(self.reload_view)
        row2.addWidget(self.cmb_filter)
        layout.addLayout(row2)

        # Nội dung log
        self.view = set_role(QPlainTextEdit(), "logView")
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(MAX_LINES)   # Dòng dài tự xuống dòng (mặc định), không cần cuộn ngang
        font = QFont("Consolas"); font.setStyleHint(QFont.Monospace); font.setPointSize(9)
        self.view.setFont(font)
        layout.addWidget(self.view, stretch=1)

        self.manager.entry.connect(self.append_entry)
        self.manager.settings_changed.connect(self.refresh_path)
        language_manager().language_changed.connect(self.retranslate_ui)
        theme_manager().theme_changed.connect(self.reload_view)     # Màu chữ log đổi theo theme
        self.retranslate_ui()
        self.reload_view()

    def retranslate_ui(self, *_):
        self.chk_file.setText(tr("log.write_file"))
        self.lbl_saved_at.setText(tr("log.saved_at"))
        for btn, key in self.action_buttons:
            btn.setText(tr(key))
        self.lbl_show.setText(tr("log.show"))
        for i, (key, _) in enumerate(LEVEL_FILTERS):
            self.cmb_filter.setItemText(i, tr(key))
        self.refresh_path()

    # ---------------- hiển thị ----------------
    def _visible(self, level):
        return LEVEL_FILTERS[self.cmb_filter.currentIndex()][1] == 0 or level in ("WARNING", "ERROR", "CRITICAL")

    @staticmethod
    def _to_html(level, line):
        # Giữ khoảng trắng đôi giữa các cột nhưng vẫn cho xuống dòng ở khoảng trắng đơn
        text = html.escape(line).replace("  ", "&nbsp;&nbsp;").replace("\n", "<br>")
        return f'<span style="color:{color(LEVEL_TOKENS.get(level, "log_info"))}">{text}</span>'

    def append_entry(self, level, line):
        if not self._visible(level):
            return
        bar = self.view.verticalScrollBar()
        at_bottom = bar.value() >= bar.maximum() - 2
        self.view.appendHtml(self._to_html(level, line))
        if at_bottom:   # Chỉ tự cuộn khi người dùng đang xem dòng mới nhất
            bar.setValue(bar.maximum())

    def reload_view(self, *_):
        """Vẽ lại từ lịch sử trong bộ nhớ (khi mở tab, đổi bộ lọc hoặc đổi theme)"""
        self.view.clear()
        lines = [self._to_html(lv, ui) for lv, _, ui in self.manager.history if self._visible(lv)]
        if lines:
            self.view.appendHtml("<br>".join(lines[-MAX_LINES:]))
        self.view.verticalScrollBar().setValue(self.view.verticalScrollBar().maximum())

    def refresh_path(self):
        if self.manager.file_enabled and self.manager.file_handler:
            path = self.manager.current_file()
            self.lbl_path.setText(path)
            self.lbl_path.setToolTip(path)
        elif self.manager.file_enabled:
            self.lbl_path.setText(tr("log.path_unwritable", dir=self.manager.log_dir))
            self.lbl_path.setToolTip(self.manager.log_dir)
        else:
            self.lbl_path.setText(tr("log.path_disabled", dir=self.manager.log_dir))
            self.lbl_path.setToolTip(self.manager.log_dir)

    # ---------------- thao tác ----------------
    def on_toggle_file(self, enabled):
        if not enabled:
            self.log.info(tr("log.msg.file_off"))   # Ghi dòng cuối trước khi tắt
        self.manager.set_file_enabled(enabled)
        if enabled:
            self.log.info(tr("log.msg.file_on", path=self.manager.current_file()))

    def choose_folder(self):
        folder = QFileDialog.getExistingDirectory(self, tr("log.dlg_choose_title"), self.manager.log_dir)
        if not folder:
            return
        ok, msg = self.manager.set_log_dir(folder)
        (self.log.info if ok else self.log.warning)(msg)

    def open_folder(self):
        os.makedirs(self.manager.log_dir, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(self.manager.log_dir))

    def export_log(self):
        default = os.path.join(self.manager.log_dir, f"{tr('log.export_prefix')}_{datetime.now():%Y%m%d_%H%M%S}.txt")
        path, _ = QFileDialog.getSaveFileName(self, tr("log.dlg_export_title"), default, tr("log.dlg_export_filter"))
        if not path:
            return
        try:
            self.manager.export(path)
            self.log.info(tr("log.msg.exported", n=len(self.manager.history), path=path))
        except OSError as ex:
            self.log.error(tr("log.msg.export_failed", path=path, err=ex))

    def clear_view(self):
        """Xoá phần hiển thị và lịch sử phiên trong bộ nhớ; file log trên đĩa giữ nguyên"""
        n = len(self.manager.history)
        self.manager.history.clear()
        self.view.clear()
        self.log.info(tr("log.msg.cleared", n=n))      # Dòng đầu tiên sau khi xoá (file log vẫn ghi đủ)
