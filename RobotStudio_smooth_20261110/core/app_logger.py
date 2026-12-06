import os
import sys
import logging
import threading
import traceback
from collections import deque
from datetime import datetime
from PyQt5.QtCore import (Qt, QObject, QTimer, QSettings, QStandardPaths, pyqtSignal, qInstallMessageHandler,
                          QtWarningMsg, QtCriticalMsg, QtFatalMsg)
from PyQt5.QtGui import QGuiApplication
from core.i18n import tr

# ==========================================
# GHI LOG DÙNG CHUNG CHO TOÀN PHẦN MỀM
#   - Mỗi trang lấy logger riêng: get_logger("Move") -> dòng log có thẻ [Move]
#   - Log hiện trực tiếp trên tab Log (qua tín hiệu Qt) và ghi ra file theo ngày:
#       <thư mục đã chọn>/robot_log_YYYY-MM-DD.txt
#   - Thư mục lưu và trạng thái bật/tắt ghi file được nhớ lại giữa các lần mở (QSettings)
# ==========================================

LOG_FORMAT = "%(asctime)s | %(levelname)-7s | %(tag)-7s | %(message)s"
DATE_FORMAT = "%Y-%m-%d %H:%M:%S"
HISTORY_SIZE = 5000          # Số dòng log giữ trong bộ nhớ (để hiển thị lại và xuất file)

def default_log_dir():
    docs = QStandardPaths.writableLocation(QStandardPaths.DocumentsLocation) or os.path.expanduser("~")
    return os.path.join(docs, "RobotStudio_Logs")

class _TagFormatter(logging.Formatter):
    """'robot.Move' -> thẻ 'Move'"""
    def format(self, record):
        record.tag = record.name.rsplit(".", 1)[-1]
        return super().format(record)

class DailyFileHandler(logging.Handler):
    """Ghi log ra <thư mục>/robot_log_YYYY-MM-DD.txt, tự sang file mới khi qua ngày"""
    def __init__(self, folder):
        super().__init__()
        self.folder = folder
        self._day = None
        self._fh = None

    def file_for_day(self, day):
        return os.path.join(self.folder, f"robot_log_{day}.txt")

    def emit(self, record):
        try:
            day = datetime.fromtimestamp(record.created).strftime("%Y-%m-%d")
            if day != self._day:
                self._close_file()
                os.makedirs(self.folder, exist_ok=True)
                self._fh = open(self.file_for_day(day), "a", encoding="utf-8")
                self._day = day
            self._fh.write(self.format(record) + "\n")
            self._fh.flush()   # Log ít và quan trọng -> ghi ngay để không mất khi phần mềm bị tắt đột ngột
        except Exception:
            self.handleError(record)

    def _close_file(self):
        if self._fh:
            self._fh.close()
        self._fh, self._day = None, None

    def close(self):
        self._close_file()
        super().close()

class _QtHandler(logging.Handler):
    def __init__(self, manager):
        super().__init__()
        self.manager = manager

    def emit(self, record):
        file_line = self.format(record)   # Định dạng đầy đủ (ngày giờ, cột thẳng hàng) để xuất file
        # Dòng gọn cho giao diện: chỉ giờ, tránh phải cuộn ngang trong khung log hẹp
        ui_line = f"{datetime.fromtimestamp(record.created):%H:%M:%S}  {record.levelname:<7}  [{record.tag}]  {record.getMessage()}"
        self.manager.history.append((record.levelname, file_line, ui_line))
        self.manager.entry.emit(record.levelname, ui_line)

class LogManager(QObject):
    entry = pyqtSignal(str, str)            # (mức log, dòng gọn) -> tab Log hiển thị
    settings_changed = pyqtSignal()         # Đổi thư mục / bật tắt ghi file

    def __init__(self):
        super().__init__()
        self.settings = QSettings("TruongXuanDu", "RobotStudio")
        self.history = deque(maxlen=HISTORY_SIZE)
        self.formatter = _TagFormatter(LOG_FORMAT, DATE_FORMAT)

        self.root = logging.getLogger("robot")
        self.root.setLevel(logging.INFO)
        self.root.propagate = False
        qt_handler = _QtHandler(self)
        qt_handler.setFormatter(self.formatter)
        self.root.addHandler(qt_handler)

        self.file_handler = None
        self.log_dir = self.settings.value("log/dir", default_log_dir(), type=str)
        self.file_enabled = self.settings.value("log/file_enabled", True, type=bool)
        if self.file_enabled and not self._attach_file_handler(self.log_dir):
            # Thư mục cũ không còn ghi được (ổ rời đã rút, mất quyền...) -> quay về thư mục mặc định
            self.log_dir = default_log_dir()
            self._attach_file_handler(self.log_dir)

    # ---------------- ghi file ----------------
    @staticmethod
    def check_writable(folder):
        try:
            os.makedirs(folder, exist_ok=True)
            probe = os.path.join(folder, ".write_test")
            with open(probe, "w", encoding="utf-8") as f:
                f.write("ok")
            os.remove(probe)
            return True
        except OSError:
            return False

    def _attach_file_handler(self, folder):
        self._detach_file_handler()
        if not self.check_writable(folder):
            return False
        self.file_handler = DailyFileHandler(folder)
        self.file_handler.setFormatter(self.formatter)
        self.root.addHandler(self.file_handler)
        return True

    def _detach_file_handler(self):
        if self.file_handler:
            self.root.removeHandler(self.file_handler)
            self.file_handler.close()
            self.file_handler = None

    def set_log_dir(self, folder):
        """Đổi thư mục lưu log. Trả về (thành công, thông báo)"""
        folder = os.path.normpath(folder)
        if not self.check_writable(folder):
            return False, tr("log.msg.dir_unwritable", dir=folder)
        self.log_dir = folder
        self.settings.setValue("log/dir", folder)
        if self.file_enabled:
            self._attach_file_handler(folder)
        self.settings_changed.emit()
        return True, tr("log.msg.dir_changed", dir=folder)

    def set_file_enabled(self, enabled):
        self.file_enabled = enabled
        self.settings.setValue("log/file_enabled", enabled)
        if enabled:
            self._attach_file_handler(self.log_dir)
        else:
            self._detach_file_handler()
        self.settings_changed.emit()

    def current_file(self):
        if not self.file_handler:
            return None
        return self.file_handler.file_for_day(datetime.now().strftime("%Y-%m-%d"))

    def export(self, path):
        """Xuất toàn bộ log của phiên làm việc hiện tại ra file người dùng chọn"""
        with open(path, "w", encoding="utf-8") as f:
            f.writelines(file_line + "\n" for _, file_line, _ in self.history)

    def shutdown(self):
        self._detach_file_handler()

_manager = None

def log_manager():
    """Khởi tạo 1 lần (sau khi đã có QApplication) và dùng chung"""
    global _manager
    if _manager is None:
        _manager = LogManager()
    return _manager

def get_logger(tag):
    return logging.getLogger(f"robot.{tag}")

QT_LOG_LEVELS = {QtWarningMsg: logging.WARNING, QtCriticalMsg: logging.ERROR, QtFatalMsg: logging.CRITICAL}

def install_excepthook():
    """Lỗi không bắt được trong phần mềm -> ghi log mức ERROR kèm traceback thay vì làm sập ứng dụng:
      - luồng giao diện (sys.excepthook)
      - luồng nền: điều khiển robot thật, đọc encoder, dựng mô hình va chạm (threading.excepthook)
      - cảnh báo / lỗi do Qt báo (qInstallMessageHandler; chạy bình thường Qt không báo gì, thông tin gỡ lỗi bỏ qua)"""
    log = get_logger("App")
    def hook(exc_type, exc, tb):
        if issubclass(exc_type, KeyboardInterrupt):
            sys.__excepthook__(exc_type, exc, tb)
            return
        log.error(tr("log.msg.unexpected", type=exc_type.__name__, err=exc,
                     tb="".join(traceback.format_exception(exc_type, exc, tb)).rstrip()))
    sys.excepthook = hook

    def thread_hook(args):
        if args.exc_type is SystemExit:
            return
        name = args.thread.name if args.thread is not None else "?"
        log.error(tr("log.msg.thread_error", thread=name, type=args.exc_type.__name__, err=args.exc_value,
                     tb="".join(traceback.format_exception(args.exc_type, args.exc_value, args.exc_traceback)).rstrip()))
    threading.excepthook = thread_hook

    busy = threading.local()        # Ghi log mà Qt lại báo -> không ghi lồng vào nhau
    def qt_handler(mode, context, message):
        level = QT_LOG_LEVELS.get(mode)
        if level is None or getattr(busy, "on", False):
            return
        busy.on = True
        try:
            where = f" ({context.file}:{context.line})" if context.file else ""
            log.log(level, tr("log.msg.qt", msg=f"{message}{where}"))
        finally:
            busy.on = False
    qInstallMessageHandler(qt_handler)

# ==========================================
# GOM THAO TÁC NHẤN GIỮ THÀNH 1 DÒNG LOG
# ==========================================
class HoldActionLog(QObject):
    """
    Nút nhấn giữ gọi hàm xử lý mỗi 20 ms -> không thể ghi log mỗi lần.
    tick(key, start) được gọi ở mỗi chu kỳ: lần đầu của một thao tác mới gọi start() để lấy dữ liệu ban đầu;
    khi không còn tick trong idle_ms (người dùng đã thả nút) hoặc chuyển sang thao tác khác,
    on_end(key, data) được gọi đúng 1 lần để ghi log tổng kết.
    """
    def __init__(self, on_end, idle_ms=150, parent=None):
        super().__init__(parent)
        self.on_end = on_end
        self.key = None
        self.data = None
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(idle_ms)
        self._timer.timeout.connect(self._on_idle)

    def _on_idle(self):
        # Giao diện có thể bị chậm 1 nhịp (vd. lần vẽ 3D đầu tiên) làm lỡ tick dù người dùng vẫn giữ nút:
        # chuột trái còn đang nhấn -> chưa coi là kết thúc thao tác
        if QGuiApplication.mouseButtons() & Qt.LeftButton:
            self._timer.start()
            return
        self.finish()

    def tick(self, key, start):
        if key != self.key:
            self.finish()
            self.key, self.data = key, start()
        self._timer.start()
        return self.data

    def finish(self):
        if self.key is None:
            return
        self._timer.stop()
        key, data = self.key, self.data
        self.key = self.data = None
        self.on_end(key, data)
