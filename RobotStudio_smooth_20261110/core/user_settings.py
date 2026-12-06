import json
from PyQt5.QtCore import QSettings, QDateTime
from kinematics.control_robot import JOINT_IDS

# ==========================================
# DỮ LIỆU NGƯỜI DÙNG LƯU GIỮA CÁC LẦN MỞ (QSettings, cùng chỗ với ngôn ngữ / theme)
#   - robot/home_point : điểm Home (JSON {khớp: giá trị}), đặt ở trang Setting, nút Home ở trang Move chạy về đây
#   - stats/first_use  : thời điểm mở phần mềm lần đầu tiên (ISO)
#   - stats/run_seconds: tổng thời gian hoạt động cộng dồn qua mọi lần mở (giây)
#   - move/step_*      : bước di chuyển của Step Mode ở trang Move
#   - move/auto_linear : nút Auto với X, Y, Z đi đường thẳng (giữ hướng TCP) thay vì nội suy góc khớp
#   - robot/serial_*   : cổng COM và baud của bộ chuyển USB-CAN dùng lần trước để kết nối robot thật
#   - robot/auto_connect : tự kết nối robot thật (cổng COM, baud trên) khi mở phần mềm
#   - robot/rail_min, robot/rail_max : giới hạn di chuyển của trục ngoài (ray GX) do người dùng đặt (mm)
#   - robot/rail_phys_min, robot/rail_phys_max : hành trình ray trong robot_config.xml lúc người dùng đặt giới hạn trên
#     (đổi hành trình trong robot_config.xml thì giới hạn đã đặt theo kịp, xem joint_limits.py)
#   - robot/rail_ik_mode, robot/rail_ik_max_travel : cách ray tham gia khi giải động học ngược
#   - robot/last_joints : tư thế robot thật đọc được lần cuối (chọn số vòng động cơ sau khi tắt / bật nguồn)
#   - layout/<tên>     : kích thước các vùng chia kéo được (trang Home, Move, Program)
#   - settings/tab     : tab nhỏ đang mở ở trang Setting
#   - ui/speed_pct     : % tốc độ chung (thanh trượt ở thanh bên)
# ==========================================

DEFAULT_STEPS = {"joint": 1.0, "mm": 5.0}   # bước khớp (°/mm), bước tịnh tiến TCP (mm)

def _settings():
    return QSettings("TruongXuanDu", "RobotStudio")

# ---------------- điểm Home ----------------
def load_home_point():
    """Điểm Home đã lưu; chưa đặt (hoặc dữ liệu hỏng) -> mọi khớp bằng 0"""
    home = {i: 0.0 for i in JOINT_IDS}
    try:
        saved = json.loads(_settings().value("robot/home_point", "{}", type=str))
        for i in JOINT_IDS:
            if str(i) in saved:
                home[i] = float(saved[str(i)])
    except (ValueError, TypeError):
        pass
    return home

def save_home_point(q):
    _settings().setValue("robot/home_point", json.dumps({str(i): round(float(q[i]), 4) for i in JOINT_IDS}))

# ---------------- thời gian hoạt động ----------------
def load_run_stats():
    """(thời điểm dùng lần đầu: QDateTime, tổng số giây đã hoạt động trước phiên này); lần đầu mở -> ghi lại mốc"""
    s = _settings()
    first = QDateTime.fromString(s.value("stats/first_use", "", type=str), "yyyy-MM-ddTHH:mm:ss")
    if not first.isValid():
        first = QDateTime.currentDateTime()
        s.setValue("stats/first_use", first.toString("yyyy-MM-ddTHH:mm:ss"))
    return first, max(0.0, s.value("stats/run_seconds", 0.0, type=float))

def save_run_seconds(total):
    _settings().setValue("stats/run_seconds", float(total))

# ---------------- kết nối robot thật (cổng Serial) ----------------
def load_serial_settings(default_baud):
    """(cổng COM, tốc độ baud) của bộ chuyển USB-CAN dùng lần trước; chế độ chạy KHÔNG được lưu: mở ở mô phỏng (trừ khi bật Tự kết nối)"""
    s = _settings()
    return s.value("robot/serial_port", "", type=str), s.value("robot/serial_baud", default_baud, type=int)

def save_serial_settings(port, baud):
    s = _settings()
    s.setValue("robot/serial_port", port)
    s.setValue("robot/serial_baud", int(baud))

def load_auto_connect():
    """Tự kết nối robot thật khi mở phần mềm (mặc định: không – luôn mở ở mô phỏng)"""
    return _settings().value("robot/auto_connect", False, type=bool)

def save_auto_connect(on):
    _settings().setValue("robot/auto_connect", bool(on))

# ---------------- giới hạn trục ngoài (ray GX) ----------------
def load_rail_limits(default_lo, default_hi):
    s = _settings()
    return s.value("robot/rail_min", default_lo, type=float), s.value("robot/rail_max", default_hi, type=float)

def save_rail_limits(lo, hi, physical=None):
    s = _settings()
    s.setValue("robot/rail_min", float(lo))
    s.setValue("robot/rail_max", float(hi))
    if physical is not None:
        s.setValue("robot/rail_phys_min", float(physical[0]))
        s.setValue("robot/rail_phys_max", float(physical[1]))

def load_rail_physical():
    """Hành trình ray trong robot_config.xml lúc lưu giới hạn ray lần cuối; None nếu chưa lưu (bản cũ)"""
    s = _settings()
    if not s.contains("robot/rail_phys_min") or not s.contains("robot/rail_phys_max"):
        return None
    return s.value("robot/rail_phys_min", 0.0, type=float), s.value("robot/rail_phys_max", 0.0, type=float)

def load_rail_ik():
    """(chế độ ray khi giải động học ngược, quãng ray tối đa mỗi lần giải mm; 0 = không giới hạn)"""
    s = _settings()
    return str(s.value("robot/rail_ik_mode", "free")), s.value("robot/rail_ik_max_travel", 0.0, type=float)

def save_rail_ik(mode, max_travel):
    s = _settings()
    s.setValue("robot/rail_ik_mode", str(mode))
    s.setValue("robot/rail_ik_max_travel", float(max_travel))

# ---------------- % tốc độ chung ----------------
def load_speed_percent(lo=1, hi=100):
    """% tốc độ lần trước (thanh trượt ở thanh bên); chưa lưu / sai -> 100 %"""
    try:
        value = int(_settings().value("ui/speed_pct", hi, type=int))
    except (TypeError, ValueError):
        value = hi
    return min(hi, max(lo, value))

def save_speed_percent(pct):
    _settings().setValue("ui/speed_pct", int(pct))

# ---------------- bước Step Mode ----------------
def load_steps():
    s = _settings()
    return {k: s.value(f"move/step_{k}", v, type=float) for k, v in DEFAULT_STEPS.items()}

def save_step(kind, value):
    _settings().setValue(f"move/step_{kind}", float(value))

# ---------------- Auto đi thẳng theo TCP ----------------
def load_auto_linear():
    return _settings().value("move/auto_linear", False, type=bool)

def save_auto_linear(on):
    _settings().setValue("move/auto_linear", bool(on))

# ---------------- tư thế robot thật lần cuối ----------------
def load_last_joints():
    """{khớp: giá trị} đọc được lần cuối khi chạy robot thật; chưa có -> {}"""
    try:
        saved = json.loads(_settings().value("robot/last_joints", "{}", type=str))
        return {i: float(saved[str(i)]) for i in JOINT_IDS if str(i) in saved}
    except (ValueError, TypeError):
        return {}

def save_last_joints(q):
    _settings().setValue("robot/last_joints", json.dumps({str(i): round(float(q[i]), 3) for i in JOINT_IDS if i in q}))

# ---------------- bố cục các vùng chia kéo được ----------------
def load_setting_tab(count):
    """Tab nhỏ mở lần trước ở trang Setting (0 … count − 1); chưa lưu / sai -> tab đầu"""
    value = _settings().value("settings/tab", 0, type=int)
    return value if 0 <= value < count else 0

def save_setting_tab(index):
    _settings().setValue("settings/tab", int(index))

def load_layout(name):
    """Kích thước (px) các vùng của 1 thanh chia; chưa lưu / dữ liệu hỏng -> None"""
    try:
        sizes = json.loads(_settings().value(f"layout/{name}", "null", type=str))
        return [int(v) for v in sizes] if isinstance(sizes, list) else None
    except (ValueError, TypeError):
        return None

def save_layout(name, sizes):
    _settings().setValue(f"layout/{name}", json.dumps([int(v) for v in sizes]))
