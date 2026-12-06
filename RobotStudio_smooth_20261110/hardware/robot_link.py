import math
import re
import struct
import threading
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from kinematics.control_robot import JOINT_IDS
from kinematics.motion_profile import sync_step
from core.app_logger import get_logger
from core.i18n import tr, joint_name
from core.user_settings import load_last_joints, save_last_joints

# ==========================================
# KẾT NỐI ROBOT: CHẾ ĐỘ MÔ PHỎNG / ROBOT THẬT
#   - Mô phỏng (mặc định, luôn bật khi mở phần mềm): chỉ chạy trên khung 3D, không gửi gì ra ngoài
#   - Robot thật: phần mềm điều khiển TRỰC TIẾP 7 động cơ RobStride RS00 / EL05 bằng Python
#     (robstride_driver_v0.py của nhóm động cơ) qua bộ chuyển USB-CAN (cổng COM, 921600) – không có vi điều khiển.
#     Phần mềm tính quỹ đạo như mô phỏng; luồng điều khiển nội suy lệnh (đồng bộ 7 khớp, giới hạn tốc độ và
#     gia tốc) và GỬI GÓC 7 KHỚP 20 LẦN/GIÂY xuống động cơ, đọc lại vị trí, tốc độ, mô-men, nhiệt độ.
#     Gán khớp <-> động cơ và giới hạn chuyển động trong config/motor_config.json (xem docs/robstride_7_motor.md)
#   An toàn:
#   - Chỉ gửi lệnh sau khi đọc được vị trí thực tế: phần mềm lấy vị trí đó làm tư thế hiện tại
#   - Lệnh gửi đi được giới hạn tốc độ và gia tốc (kéo thanh trượt nhanh cũng không làm robot giật)
#   - Lệch bám (encoder so với lệnh) quá ngưỡng, quá nhiệt -> giữ tại vị trí thực tế và khóa (như va chạm)
#   - Không nhận được vị trí thực tế trong FEEDBACK_TIMEOUT_S giây, động cơ báo lỗi (khung Type 2 / Type 21)
#     hoặc tự thoát trạng thái chạy -> ngắt lực, về mô phỏng
# ==========================================

DEFAULT_BAUD = 921600       # Bộ chuyển USB-CAN kiểu lệnh AT của động cơ RobStride
BAUD_RATES = [115200, 230400, 460800, 921600, 1000000, 2000000]
FEEDBACK_TIMEOUT_S = 2.0    # Không nhận được vị trí thực tế lâu hơn -> mất kết nối
LAST_POSE_SAVE_S = 5.0      # Lưu tư thế robot thật mỗi 5 s (chọn số vòng động cơ sau khi tắt / bật nguồn)

def fmt_joint_values(q):
    return ", ".join(f"{joint_name(i)}={q[i]:.2f}" for i in JOINT_IDS)

def resample_target(hist, t, latest):
    """Đích tại thời điểm t, nội suy tuyến tính trên chuỗi [(thời điểm, đích)] giao diện đã gửi (tăng dần theo thời
    gian); t sau đích cuối -> đích mới nhất, t trước đích đầu -> đích đầu"""
    if not hist or t >= hist[-1][0]:
        return dict(latest)
    if t <= hist[0][0]:
        return dict(hist[0][1])
    for (ta, qa), (tb, qb) in zip(hist, hist[1:]):
        if t <= tb:
            s = (t - ta) / (tb - ta) if tb > ta else 1.0
            return {k: qa[k] + (qb[k] - qa[k]) * s for k in qb}
    return dict(latest)

def available_ports():
    """[(tên cổng, mô tả)] các cổng COM đang có trên máy"""
    try:
        from PyQt5.QtSerialPort import QSerialPortInfo
    except ImportError:
        return []
    return [(p.portName(), p.description()) for p in QSerialPortInfo.availablePorts()]

# =====================================================================
# 7 ĐỘNG CƠ ROBSTRIDE TRÊN BUS CAN (bộ chuyển USB-CAN kiểu lệnh AT), ĐIỀU KHIỂN TRỰC TIẾP BẰNG PYTHON
#   Theo quy tắc của GUI V29 nhóm động cơ (D:/DATN/Sofware/Chien, HUONG_DAN_7_MOTOR.md):
#   - Mọi khung gửi lên cổng COM dùng chung cách nhau ít nhất 6 ms (driver tự giãn cách) -> 7 lệnh mất ~42 ms,
#     nên chu kỳ điều khiển là CONTROL_PERIOD_S = 50 ms (20 lần/giây)
#   - Trước khi bật lực: STOP có xác nhận -> chế độ điều khiển có đọc lại -> trần tốc độ -> ghi vị trí giữ (HOLD) có
#     đọc lại -> ENABLE có xác nhận. Bước nào không xác nhận được thì dừng, báo đúng động cơ / bước, KHÔNG bật lực
#   - Chế độ điều khiển chọn ở trang Setting (motion.control_mode): CSP (mặc định) / PP gửi vị trí loc_ref mỗi chu kỳ;
#     MIT gửi khung Type 1 (vị trí, vận tốc, kp, kd). Khớp quay quá ±720° trục động cơ (ray GX) vượt dải khung MIT
#     nên vẫn chạy CSP. Ngắt kết nối: STOP rồi trả động cơ về chế độ CSP
#   - Mở cổng COM và mọi bước kết nối chạy ở luồng riêng; lỗi -> báo lên giao diện, không treo phần mềm
#   Mỗi chu kỳ: nội suy lệnh (sync_step) -> gửi loc_ref cho các khớp có lực -> đọc khung Type 2 (vị trí,
#   tốc độ, mô-men, nhiệt độ, bit lỗi) -> kiểm tra lệch bám / nhiệt độ / mô-men -> gửi trạng thái lên giao diện
# =====================================================================
COMM_FEEDBACK = 2
CONTROL_PERIOD_S = 0.05                   # Chu kỳ điều khiển (7 khung × 6 ms giãn cách + đọc phản hồi)
ADAPTER_SETTLE_S = 0.4                    # Chờ bộ chuyển USB-CAN sẵn sàng sau khi mở cổng + AT+AT
CONNECT_READ_TIMEOUT_S = 0.10             # Chờ trả lời mỗi lần đọc encoder khi kết nối (như GUI V29: 100 ms)
CONNECT_READ_RETRIES = 6                  # Số lần hỏi lại 1 động cơ trong mỗi vòng đọc
CONNECT_READ_ROUNDS = 2                   # Còn động cơ chưa trả lời -> quét lại riêng các động cơ đó
VERIFY_ATTEMPTS = 8                       # Số lần thử mỗi bước có xác nhận khi kết nối (STOP, CSP, HOLD, ENABLE):
                                          # bus hay mất khung nên thử nhiều hơn GUI V29 (3), mỗi lần vẫn chờ 100 ms
HOLD_REF_TOL_DEG = 0.10                   # Vị trí giữ đọc lại phải khớp giá trị đã ghi (° trục động cơ)
LIMIT_TOL = {True: 5.0, False: 5.0}       # Dung sai kiểm tra giới hạn khi kết nối (mm cho GX, ° cho khớp quay)
FRESH_S = 0.15                            # Vị trí cũ hơn -> đọc lại thanh ghi 0x7019 (mỗi chu kỳ tối đa 1 động cơ)
FEEDBACK_EMIT_S = 0.10                    # Gửi vị trí thực tế lên giao diện 10 lần/giây
TELEMETRY_EMIT_S = 0.20                   # Gửi bảng trạng thái động cơ 5 lần/giây
FEEDBACK_MAX_AGE_S = 0.6                  # Chỉ gửi khi vị trí của cả 7 động cơ đều mới hơn mức này
TORQUE_WARN_TIME_S = 0.5                  # Mô-men gần tối đa liên tục lâu hơn -> cảnh báo
TEMP_HYSTERESIS_C = 5.0                   # Nhiệt độ phải giảm chừng này dưới ngưỡng mới cảnh báo lại
# Chống rung: lệnh vị trí chỉ gửi 20 lần/giây. Vòng vị trí CSP của động cơ (v = loc_kp·sai số) với loc_kp mặc định
# ~40 /s đuổi kịp mỗi bậc lệnh trong ~25 ms rồi đứng chờ -> tốc độ dao động mạnh ở 20 Hz (rung lắc). Ghi loc_kp nhỏ
# (mục motion, mặc định 8 /s) để động cơ chạy liên tục giữa 2 lệnh, và gửi lệnh đi trước vận tốc·(1/loc_kp) để bù
# độ trễ của vòng vị trí (không còn lệch bám khi chạy đều).
# Đích từ giao diện (nhịp ~20 ms, dao động 19–40 ms) được nội suy theo thời gian: mỗi chu kỳ lấy đích tại
# (bây giờ − target_delay_s) trên chuỗi (thời điểm, đích) đã nhận -> vận tốc lệnh đều mà robot vẫn đi đúng quỹ đạo
# thời gian của mô phỏng, chỉ trễ cố định target_delay_s (bộ lọc bậc 1 trước đây làm robot trễ ~0,2 s và về đích
# muộn ~0,6 s vì đích tiến dần theo hàm mũ)
RAIL_KEY = 2                              # Khoá khớp của ray GX
TARGET_GAP_S = 0.15                       # Hai đích liền nhau cách xa hơn -> đích mới là bậc nhảy, không nội suy qua
TARGET_HISTORY_S = 1.0                    # Giữ chuỗi đích trong khoảng thời gian này
REG_LOC_KP = 0x701E                       # loc_kp – hệ số vòng vị trí CSP (giao thức RobStride)
# Bit lỗi trong khung Type 2 (bit 16..21 của CAN ID). Theo giao thức RobStride (RobStride/Python_Sample,
# tài liệu giao thức EDULITE_A3): bit 16 thấp áp, 17 quá dòng 3 pha, 18 quá nhiệt, 19 lỗi encoder từ,
# 20 kẹt / quá tải, 21 chưa hiệu chỉnh
FAULT_KEYS = ("fault_undervoltage", "fault_overcurrent", "fault_overtemp", "fault_magnetic", "fault_stall",
              "fault_uncalibrated")
# Khung báo lỗi động cơ tự gửi (Type 21): byte 0..3 = từ lỗi, byte 4..7 = từ cảnh báo (little-endian).
# Có các lỗi không nằm trong bit lỗi Type 2 (quá áp, lỗi chip driver, lỗi từng pha...)
COMM_FAULT_REPORT = 21
FAULT_REPORT_KEYS = {0: "fault_overtemp", 1: "fault_driver", 2: "fault_undervoltage", 3: "fault_overvoltage",
                     4: "fault_phase_b", 5: "fault_phase_c", 7: "fault_uncalibrated", 8: "fault_hw_id",
                     9: "fault_pos_init", 14: "fault_stall", 16: "fault_phase_a"}
# Trạng thái động cơ trong khung Type 2 (bit 22..23): 0 Reset (không lực), 1 hiệu chỉnh, 2 đang chạy
RUN_STATE_RUN = 2
RUN_STATE_FRAMES = 3                      # Số khung liên tiếp báo "không chạy" thì coi là động cơ đã tự ngắt lực

def fault_text(bits):
    """Bit lỗi khung Type 2 -> tên lỗi theo ngôn ngữ đang chọn (kèm mã hex)"""
    names = [tr(f"robot.{key}") for n, key in enumerate(FAULT_KEYS) if bits & (1 << n)]
    return f"0x{bits:02X}" + (f" – {', '.join(names)}" if names else "")

def fault_report_text(word):
    """Từ lỗi khung Type 21 -> tên lỗi (kèm mã hex)"""
    names = [tr(f"robot.{key}") for n, key in sorted(FAULT_REPORT_KEYS.items()) if word & (1 << n)]
    return f"0x{word:08X}" + (f" – {', '.join(names)}" if names else "")

def driver_error_text(ex):
    """Lỗi của driver -> câu ngắn cho người dùng; "fault bits 0x.." đổi sang tên lỗi"""
    msg = str(ex).split(";")[0]
    found = re.search(r"fault bits 0x([0-9A-Fa-f]+)", msg)
    return fault_text(int(found.group(1), 16)) if found else msg

def parse_feedback(payload, profile):
    """Khung Type 2: (vị trí rad, tốc độ rad/s, mô-men Nm, nhiệt độ °C) – 4 số 16 bit big-endian"""
    p_raw, v_raw, t_raw, temp_raw = struct.unpack(">HHHH", payload)
    lo, hi = profile.p_range
    return (p_raw / 65535.0 * (hi - lo) + lo,
            v_raw / 65535.0 * 2.0 * profile.v_max - profile.v_max,
            t_raw / 65535.0 * 2.0 * profile.t_max - profile.t_max,
            temp_raw / 10.0)

def mit_frame(drv, pos_rad, vel_rad, kp, kd, torque_nm=0.0, comm_motion=1):
    """Khung lệnh chế độ MIT (Communication Type 1): vị trí, vận tốc, kp, kd, mô-men bù – mã hoá như
    RobStrideDriver.mit_control nhưng chỉ dựng khung, không chờ trả lời (luồng điều khiển gửi đủ 7 khung rồi mới đọc
    chung các khung Type 2 trả về)"""
    prof = drv.profile

    def u16(x, lo, hi):
        return int(round((min(max(x, lo), hi) - lo) / (hi - lo) * 65535))

    p_lo, p_hi = prof.p_range
    data = (u16(pos_rad, p_lo, p_hi).to_bytes(2, "big") + u16(vel_rad, -prof.v_max, prof.v_max).to_bytes(2, "big")
            + u16(kp, 0.0, 500.0).to_bytes(2, "big") + u16(kd, 0.0, 5.0).to_bytes(2, "big"))
    can_id = ((comm_motion & 0x1F) << 24) | (u16(torque_nm, -prof.t_max, prof.t_max) << 8) | (drv.motor_id & 0xFF)
    return b"AT" + ((can_id << 3) | 0x04).to_bytes(4, "big") + bytes([8]) + data + b"\r\n"

def _pyserial_factory(port, baud):
    """Mở cổng giống robstride_driver_v0 (DTR/RTS tắt để bộ chuyển USB-CAN không bị reset)"""
    import serial
    ser = serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                        stopbits=serial.STOPBITS_ONE, timeout=0.03, write_timeout=0.15,
                        rtscts=False, dsrdtr=False)
    ser.dtr = False
    ser.rts = False
    time.sleep(0.05)
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    return ser

class ConnectError(RuntimeError):
    """Lỗi khi kết nối: thông báo đã dịch sẵn, hiện thẳng cho người dùng"""

class RobStrideBackend(QObject):
    ready = pyqtSignal(str, dict)       # (thông tin, vị trí thực tế đầu tiên)
    zero_set = pyqtSignal(dict)         # Hiệu chỉnh mốc 0: {khớp: zero_deg mới} (vị trí encoder lúc bấm OK)
    ratio_set = pyqtSignal(float)       # Đã đổi tỉ số truyền ray GX (mm / vòng trục ra động cơ), robot không chạy
    progress = pyqtSignal(str)          # Bước kết nối đang làm (hiện ở dòng trạng thái trang Setting)
    feedback = pyqtSignal(dict)         # vị trí thực tế (encoder) trong lúc chạy
    telemetry = pyqtSignal(dict)        # {khớp: {pos, cmd, err, vel, torque, torque_pct, temp, fresh, free}}
    held = pyqtSignal(dict)             # đã dừng, giữ tại tư thế này (lệnh) – các trang đồng bộ theo
    safety_stop = pyqtSignal(str, dict) # (khoá lý do, tham số): lệch bám / quá nhiệt -> đã tự giữ vị trí thực tế
    warning = pyqtSignal(str, dict)     # (khoá log, tham số): nhiệt độ / mô-men cao
    failed = pyqtSignal(str)            # lỗi nghiêm trọng / kết nối không được -> ngắt kết nối
    handshake_timeout_s = 20.0           # Mở cổng + 4 bước có xác nhận cho 7 động cơ mất vài giây

    def __init__(self, serial_factory=_pyserial_factory, config_path=None, parent=None):
        super().__init__(parent)
        self._factory = serial_factory
        self._config_path = config_path
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.last_joints = {}           # Tư thế đọc được lần cuối (chọn số vòng động cơ sau khi tắt / bật nguồn)
        self.check_limits = True        # False: kết nối để hiệu chỉnh mốc 0 – không từ chối khi khớp ngoài giới hạn
        self._orig_kp = {}              # loc_kp ban đầu của từng động cơ (ghi trả lại khi ngắt kết nối)
        self._lead = {}                 # Thời gian gửi lệnh đi trước (s) = 1 / loc_kp đã ghi được
        self.clamp_limits = True        # False: đang hiệu chỉnh mốc 0 – không kẹp lệnh vào giới hạn (mốc cũ có thể sai)
        self._rezero_req = None
        self._ratio_req = None          # Tỉ số truyền ray mới (mm / vòng) chờ áp dụng ở chu kỳ sau
        self._target = None
        self._hist = []                 # [(thời điểm, đích)] giao diện đã gửi – nội suy đích theo thời gian
        self._hold_req = None           # None | "command" (giữ tại lệnh) | "actual" (giữ tại vị trí encoder)
        self._blocked = False           # Đã dừng vì an toàn -> bỏ qua lệnh mới tới khi resume() (người dùng Mở khóa)
        self._resumed = False
        self._release_req = None        # Tập khớp cần thả lực (mở phanh) – luồng điều khiển áp dụng ở chu kỳ sau
        self._operation_busy = threading.Event()  # CAN transaction có ACK đồng bộ; không phải mất kết nối
        self._release_hold = {}         # {khớp: % mô-men tối đa giữ lại khi được thả} (thiếu / 0 = thả hoàn toàn)
        self._keep_req = False          # Thoát phần mềm, giữ lực: đóng phanh, giữ tại chỗ rồi thoát KHÔNG gửi STOP
        self._kept = False              # Luồng đã thoát mà động cơ vẫn giữ lực
        self._running = False           # Đã kết nối xong, đang ở vòng điều khiển
        self.took_over = set()          # Khớp đang giữ lực từ trước khi kết nối -> đã tiếp quản, không ngắt lực
        self._thread = None
        self.motors = {}

    # ---------------- giao diện chung (gọi từ luồng giao diện, không chặn) ----------------
    def open(self, port, baud):
        """Kiểm tra cấu hình rồi mở cổng + kết nối ở luồng riêng; lỗi về sau báo qua tín hiệu failed"""
        from hardware.motor_config import (load_motor_config, load_motion_limits, load_control_mode, load_mit_gains,
                                           MotorConfigError)
        from kinematics.joint_limits import joint_limits
        try:
            from hardware import robstride_driver_v0  # noqa: F401  (cần pyserial)
        except ImportError as ex:
            return False, tr("log.robot.rs_no_pyserial", err=ex)
        try:
            _, self.motors = load_motor_config(path=self._config_path)
        except MotorConfigError as ex:
            return False, str(ex)
        self.motion = load_motion_limits(path=self._config_path)
        self._release_hold = dict(self.motion["release_hold_pct"])
        self.control = load_control_mode(path=self._config_path)      # (chế độ, Kp/Kd trung bình để tương thích log cũ)
        self.mit_gains = load_mit_gains(path=self._config_path)       # {khóa khớp: (Kp, Kd)}
        self.modes = {}                                                # Chế độ thực dùng của từng khớp
        self.limits = joint_limits().limits()
        self._thread = threading.Thread(target=self._run, args=(port, baud), daemon=True)
        self._thread.start()
        return True, ""

    def send_joints(self, q):
        """Đích mới (luồng điều khiển nội suy theo thời gian rồi tự nội suy tới đó); bị bỏ qua khi đang dừng vì an toàn"""
        with self._lock:
            if not self._blocked:
                now = time.monotonic()
                if self._hist and now - self._hist[-1][0] > TARGET_GAP_S:
                    self._hist = []             # Lâu không có đích mới -> đích này là bậc nhảy, không nội suy qua khoảng trống
                self._hist.append((now, dict(q)))
                while len(self._hist) > 2 and now - self._hist[0][0] > TARGET_HISTORY_S:
                    self._hist.pop(0)
                self._target = dict(q)

    def release(self, keys):
        """Mở phanh: thả lực các khớp trong keys (xoay tay được), các khớp còn lại giữ lực.
        keys rỗng -> bật lực lại tất cả, giữ ngay tại vị trí hiện tại"""
        with self._lock:
            self._release_req = set(keys)
            self._target, self._hist = None, []

    def hold(self, at_actual=False):
        """Dừng ngay và giữ vị trí (động cơ vẫn có lực): tại lệnh đang gửi, hoặc tại vị trí encoder.
        Khớp đang mở phanh được bật lực lại. Sau đó mọi lệnh mới bị bỏ qua tới khi resume()"""
        with self._lock:
            self._release_req = set()
            self._blocked = True
            self._target, self._hist = None, []
            if self._hold_req != "actual":
                self._hold_req = "actual" if at_actual else "command"

    def rezero(self, keys):
        """Hiệu chỉnh mốc 0: lấy vị trí encoder hiện tại của các khớp làm mốc 0 (robot vẫn giữ lực, không chạy)"""
        with self._lock:
            self._rezero_req = list(keys)
            self._target, self._hist = None, []

    def set_rail_ratio(self, mm_per_rev):
        """Đổi tỉ số truyền ray GX ngay khi đang chạy: góc động cơ của lệnh đang gửi giữ nguyên (robot không chạy),
        chỉ đổi cách quy góc động cơ ra mm"""
        with self._lock:
            self._ratio_req = float(mm_per_rev)
            self._target, self._hist = None, []

    def resume(self):
        """Người dùng đã Mở khóa: nhận lệnh trở lại"""
        with self._lock:
            self._blocked = False
            self._resumed = True

    def set_release_hold(self, values):
        """% mô-men tối đa giữ lại ở khớp được thả, riêng từng khớp ({khớp: %}; khớp không có trong values giữ mức cũ).
        Áp dụng ngay cho khớp đang thả có giữ lực, lần thả sau dùng mức mới"""
        clean = {k: max(0.0, min(100.0, float(v))) for k, v in values.items()}
        with self._lock:
            self._release_hold = {**self._release_hold, **clean}     # Đổi cả dict: luồng điều khiển đọc không cần khoá

    def close(self, wait=False, keep_torque=False):
        """Yêu cầu luồng dừng: luồng tự gửi STOP (ngắt lực) cho cả 7 động cơ rồi đóng cổng.
        keep_torque=True (thoát phần mềm, người dùng chọn Giữ lực): luồng đóng phanh các khớp đang thả, giữ tại lệnh
        hiện tại rồi thoát KHÔNG gửi STOP – động cơ giữ lực chừng nào còn điện. Không kịp thì STOP như thường.
        wait=False (mặc định): không chặn giao diện; wait=True (đóng phần mềm): chờ tối đa 5 s"""
        current = self._thread is not None and self._thread is threading.current_thread()
        if keep_torque and self._running and self.is_alive() and not current:
            with self._lock:
                self._release_req = set()
                self._target, self._hist = None, []
                self._hold_req = self._hold_req or "command"
                self._keep_req = True
            self._thread.join(timeout=3.0)
            if not self._thread.is_alive():
                return
        self._stop.set()
        if wait and self._thread is not None and not current:
            self._thread.join(timeout=5.0)

    @property
    def kept_torque(self):
        """Luồng đã thoát mà động cơ vẫn giữ lực (thoát phần mềm có chọn Giữ lực)"""
        return self._kept

    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()

    # ---------------- các bước kết nối có xác nhận ----------------
    def _check(self, ok, key, **kw):
        if self._stop.is_set():
            raise ConnectError("")                   # Người dùng huỷ: không báo lỗi
        if not ok:
            raise ConnectError(tr(key, **kw))

    def _wake_adapter(self, drv, ser):
        """AT+AT rồi chờ bộ chuyển USB-CAN sẵn sàng, bỏ các byte rác nhận được trong lúc khởi động"""
        drv._send_raw(b"AT+AT\r\n", wait=0.05)
        self._stop.wait(ADAPTER_SETTLE_S)
        with drv._lock:
            ser.reset_input_buffer()

    def _read_all_positions(self, drivers, reg_mech_pos):
        """Đọc encoder cả 7 động cơ. Bus hay mất khung (nhật ký GUI V29: khoảng 1/3 lần hỏi không có trả lời)
        nên mỗi lần chờ 100 ms, hỏi lại tối đa 6 lần, rồi quét lại riêng các động cơ còn thiếu"""
        pos = {}
        for _ in range(CONNECT_READ_ROUNDS):
            for key, drv in drivers.items():
                if key in pos:
                    continue
                for _ in range(CONNECT_READ_RETRIES):
                    self._check(True, "")
                    p = drv.read_param(reg_mech_pos, timeout=CONNECT_READ_TIMEOUT_S)
                    if p is not None and math.isfinite(p):
                        pos[key] = p
                        break
            if len(pos) == len(drivers):
                break
        return pos

    def _stop_all_verified(self, drivers, clear_fault=False):
        """Gửi STOP cho cả 7 động cơ trước, rồi mới chờ xác nhận từng động cơ; trả về danh sách lỗi.
        clear_fault: STOP kèm xoá lỗi đã chốt (chỉ dùng khi kết nối; lỗi còn nguyên nhân sẽ báo lại ngay)"""
        errors = []
        for drv in drivers.values():
            try:
                drv.disable(clear_fault=clear_fault)
            except Exception as ex:
                errors.append(f"M{drv.motor_id}: {ex}")
        for key, drv in drivers.items():
            try:
                drv.disable_verified(retries=VERIFY_ATTEMPTS)
            except Exception:
                errors.append(f"{self.motors[key].joint} (CAN ID {drv.motor_id})")
        return errors

    def _prepare_hold(self, key, drv, regs):
        """Đọc vị trí mới, ghi làm loc_ref và đọc lại để xác nhận (động cơ đang ngắt lực, hoặc đang giữ lực khi tiếp
        quản – ghi đúng vị trí đang đứng nên không chạy). Trả về vị trí (rad)"""
        m = self.motors[key]

        def read(reg):
            # Bus hay mất khung: mỗi lần đọc được hỏi lại riêng, không bắt làm lại cả chuỗi
            for _ in range(VERIFY_ATTEMPTS):
                self._check(True, "")
                v = drv.read_param(reg, timeout=0.10)
                if v is not None and math.isfinite(v):
                    return v
            return None

        p = read(regs["MECH_POS"])
        if p is not None:
            for _ in range(VERIFY_ATTEMPTS):
                drv.write_param_float(regs["LOC_REF"], p, wait=0.009)
                back = read(regs["LOC_REF"])
                if back is None:
                    break
                if abs(math.degrees(back - p)) <= HOLD_REF_TOL_DEG:
                    return p
                # Đọc lại khác giá trị đã ghi (khung ghi bị mất) -> ghi lại
        raise ConnectError(tr("log.robot.rs_hold_fail", joint=m.joint, id=m.can_id))

    def _write_speed_limit(self, key, drv, speed, regs, reg=None):
        """Ghi trần tốc độ (limit_spd của CSP; reg khác: vel_max / acc_set của PP) có xác nhận (động cơ trả khung
        Type 2 không có bit lỗi). True = đã xác nhận"""
        m = self.motors[key]
        for _ in range(VERIFY_ATTEMPTS):
            self._check(True, "")
            try:
                if drv.write_param_float_ack(regs["LIMIT_SPD"] if reg is None else reg, speed, timeout=0.10):
                    return True
            except RuntimeError as ex:                       # Khung trả về có bit lỗi
                self.warning.emit("log.robot.rs_detail", {"detail": str(ex)})
                raise ConnectError(tr("log.robot.rs_enable_fail", joint=m.joint, id=m.can_id,
                                      err=driver_error_text(ex)))
        return False

    def _set_loc_kp(self, key, drv):
        """Chống rung: ghi hệ số vòng vị trí loc_kp (mục motion) trước khi bật lực / khi tiếp quản, đọc lại để xác nhận; nhớ giá trị
        cũ để trả lại khi ngắt kết nối. Không ghi được thì vẫn chạy (không gửi lệnh đi trước) và ghi cảnh báo"""
        kp = float(self.motion.get("loc_kp") or 0.0)
        self._lead[key] = 0.0
        if kp <= 0:
            return
        m = self.motors[key]

        def read():
            for _ in range(VERIFY_ATTEMPTS):
                self._check(True, "")
                v = drv.read_param(REG_LOC_KP, timeout=0.10)
                if v is not None and math.isfinite(v):
                    return v
            return None

        if key not in self._orig_kp:
            old = read()
            if old is None:
                self.warning.emit("log.robot.lockp_fail", {"joint": m.joint, "id": m.can_id})
                return
            self._orig_kp[key] = old
        for _ in range(VERIFY_ATTEMPTS):
            drv.write_param_float(REG_LOC_KP, kp, wait=0.009)
            back = read()
            if back is not None and abs(back - kp) < 1e-3:
                self._lead[key] = 1.0 / kp
                return
        self.warning.emit("log.robot.lockp_fail", {"joint": m.joint, "id": m.can_id})

    def _restore_loc_kp(self, drivers):
        """Trả lại loc_kp ban đầu cho các động cơ (động cơ đã dừng) – để GUI nhóm động cơ dùng như cũ"""
        for key, old in self._orig_kp.items():
            try:
                drivers[key].write_param_float(REG_LOC_KP, old, wait=0.009)
            except Exception:
                pass

    def _enable_motor(self, key, drv, speed, regs, mode="csp", accel=None):
        """Chuỗi bật lực có xác nhận cho 1 động cơ đã STOP: chế độ điều khiển (csp / pp / mit) -> trần tốc độ -> HOLD
        -> ENABLE -> ghi lại trần tốc độ (MIT: gửi ngay khung giữ tại chỗ). Trả về vị trí giữ (rad)"""
        m = self.motors[key]
        run_mode = regs["MODES"][mode]
        cur = drv.read_param_u8(regs["RUN_MODE"], timeout=0.10)
        if cur != run_mode:
            self._check(drv.write_mode_stopped(run_mode, self._stop, retries=VERIFY_ATTEMPTS), "log.robot.rs_mode_fail",
                        joint=m.joint, id=m.can_id)
        # Trần tốc độ: ghi có xác nhận (khung bị mất thì động cơ vẫn giữ trần tốc độ cũ)
        if mode == "csp":
            self._check(self._write_speed_limit(key, drv, speed, regs), "log.robot.rs_enable_fail",
                        joint=m.joint, id=m.can_id, err="limit_spd")
            self._set_loc_kp(key, drv)
        else:
            self._lead[key] = 0.0                    # Lệnh đi trước chỉ để bù vòng vị trí loc_kp của CSP
            if mode == "pp":
                for reg, value, name in ((regs["VEL_MAX"], speed, "vel_max"), (regs["ACC_SET"], accel, "acc_set")):
                    self._check(self._write_speed_limit(key, drv, value, regs, reg=reg), "log.robot.rs_enable_fail",
                                joint=m.joint, id=m.can_id, err=name)
        p = self._prepare_hold(key, drv, regs)
        try:
            ok = drv.enable_verified(self._stop, retries=VERIFY_ATTEMPTS)
        except RuntimeError as ex:
            # Thông báo ngắn cho người dùng (bit lỗi đổi sang tên lỗi); chi tiết khung truyền ghi vào nhật ký
            self.warning.emit("log.robot.rs_detail", {"detail": str(ex)})
            raise ConnectError(tr("log.robot.rs_enable_fail", joint=m.joint, id=m.can_id, err=driver_error_text(ex)))
        self._check(ok, "log.robot.rs_enable_fail", joint=m.joint, id=m.can_id, err="-")
        if mode == "mit":
            # MIT vừa bật lực chưa có lệnh (kp = 0, khớp có thể rơi theo trọng lực): gửi ngay khung giữ tại chỗ
            kp, kd = self.mit_gains[key]
            with drv._lock:
                drv._write_all_locked(mit_frame(drv, p, 0.0, kp, kd))
        elif mode == "pp":
            self._write_speed_limit(key, drv, speed, regs, reg=regs["VEL_MAX"])
        else:
            # Trình tự chế độ CSP của hãng (RobStride/Python_Sample, tài liệu EDULITE_A3): ENABLE -> limit_spd -> loc_ref.
            # Ghi lại trần tốc độ sau khi bật lực cho chắc; đã xác nhận trước ENABLE nên lần này không bắt buộc
            self._write_speed_limit(key, drv, speed, regs)
        return p

    def _probe_running(self, drv, p, regs, mode):
        """Động cơ đang giữ lực từ trước (lần trước thoát phần mềm có chọn Giữ lực)? Hỏi bằng lệnh ghi loc_ref = vị trí
        vừa đọc – vô hại: đang giữ lực thì giữ đúng chỗ đang đứng, đang ngắt lực thì không có tác dụng; động cơ trả khung
        Type 2 có trạng thái chạy và bit lỗi. Trả về "off" (không lực / không trả lời), "ok" (chạy đúng chế độ, không
        lỗi – tiếp quản được), "mode" (chạy chế độ khác) hoặc "fault" (có bit lỗi)"""
        from hardware.robstride_driver_v0 import COMM_WRITE_PARAM, COMM_FEEDBACK
        data = regs["LOC_REF"].to_bytes(2, "little") + b"\0\0" + struct.pack("<f", p)
        frame = drv._frame(COMM_WRITE_PARAM, drv.host_id, data)
        for _ in range(VERIFY_ATTEMPTS):
            self._check(True, "")
            reply = drv._request_response(frame, COMM_FEEDBACK, lambda payload: True, 0.10, return_frame=True)
            if reply is None:
                continue
            can_id = reply[0]
            if (can_id >> 22) & 0x03 != RUN_STATE_RUN:
                return "off"
            if (can_id >> 16) & 0x3F:
                return "fault"
            for _ in range(VERIFY_ATTEMPTS):
                self._check(True, "")
                cur = drv.read_param_u8(regs["RUN_MODE"], timeout=0.10)
                if cur is not None:
                    return "ok" if cur == regs["MODES"][mode] else "mode"
            return "mode"                                # Không đọc được chế độ: không tiếp quản (ngắt lực, bật lại)
        return "off"

    def _take_over_motor(self, key, drv, speed, regs, mode="csp", accel=None):
        """Tiếp quản động cơ đang giữ lực đúng chế độ: KHÔNG STOP (tay máy không rơi) – ghi trần tốc độ / hệ số vòng vị
        trí như khi bật lực, giữ tại vị trí hiện tại (MIT: gửi ngay khung giữ). Trả về vị trí giữ (rad)"""
        m = self.motors[key]
        if mode == "csp":
            self._check(self._write_speed_limit(key, drv, speed, regs), "log.robot.rs_enable_fail",
                        joint=m.joint, id=m.can_id, err="limit_spd")
            self._set_loc_kp(key, drv)
        else:
            self._lead[key] = 0.0
            if mode == "pp":
                for reg, value, name in ((regs["VEL_MAX"], speed, "vel_max"), (regs["ACC_SET"], accel, "acc_set")):
                    self._check(self._write_speed_limit(key, drv, value, regs, reg=reg), "log.robot.rs_enable_fail",
                                joint=m.joint, id=m.can_id, err=name)
        p = self._prepare_hold(key, drv, regs)
        if mode == "mit":
            kp, kd = self.mit_gains[key]
            with drv._lock:
                drv._write_all_locked(mit_frame(drv, p, 0.0, kp, kd))
        return p

    # ---------------- luồng điều khiển ----------------
    def _run(self, port, baud):
        from hardware.robstride_driver_v0 import (RobStrideDriver, PROFILE_RS00, PROFILE_EL05, COMM_WRITE_PARAM,
                                                  COMM_MOTION, RUN_MODE_OPERATION, RUN_MODE_POSITION,
                                                  RUN_MODE_POSITION_CSP, REG_LIMIT_SPD, REG_LOC_REF, REG_VEL_MAX,
                                                  REG_ACC_SET, REG_MECH_POS, REG_RUN_MODE)
        from hardware.motor_config import type2_feedback_ok
        regs = {"LIMIT_SPD": REG_LIMIT_SPD, "LOC_REF": REG_LOC_REF, "MECH_POS": REG_MECH_POS, "RUN_MODE": REG_RUN_MODE,
                "VEL_MAX": REG_VEL_MAX, "ACC_SET": REG_ACC_SET,
                "MODES": {"csp": RUN_MODE_POSITION_CSP, "pp": RUN_MODE_POSITION, "mit": RUN_MODE_OPERATION}}
        profiles = {"RS00": PROFILE_RS00, "EL05": PROFILE_EL05}
        lock = threading.Lock()
        drivers, ser, modes, soft = {}, None, {}, set()
        mo = self.motion
        try:
            # 1. Mở cổng COM (ở luồng này: cổng lỗi / bị chiếm / treo không làm đứng giao diện)
            self.progress.emit(tr("log.robot.step_open", port=port))
            try:
                ser = self._factory(port, baud)
            except Exception as ex:
                raise ConnectError(tr("log.robot.rs_port_fail", port=port, err=ex))
            for key, m in self.motors.items():
                drivers[key] = RobStrideDriver(port=None, profile=profiles[m.profile], motor_id=m.can_id,
                                               _shared_ser=ser, _shared_lock=lock)
            self._wake_adapter(drivers[JOINT_IDS[0]], ser)

            # 2. Đọc encoder của cả 7 động cơ: thiếu động cơ nào -> báo đúng khớp / CAN ID
            self.progress.emit(tr("log.robot.step_read"))
            pos = self._read_all_positions(drivers, REG_MECH_POS)
            missing = [f"{m.joint} (CAN ID {m.can_id})" for key, m in self.motors.items() if key not in pos]
            if missing:
                raise ConnectError(tr("log.robot.rs_missing", motors=", ".join(missing)))

            # 3. Đổi encoder -> giá trị khớp, kiểm tra trong giới hạn (sai can_id / direction / zero_deg sẽ lộ ra ở đây).
            #    Sau khi tắt nguồn động cơ chỉ nhớ góc trong 1 vòng: chọn số vòng để giá trị khớp nằm trong giới hạn,
            #    mốc 0 của lần kết nối này dịch theo (không ghi vào file) -> lệnh gửi xuống đúng hệ góc động cơ đang báo
            joints = {}
            for key, p in pos.items():
                m, (lo, hi) = self.motors[key], self.limits[key]
                tol = LIMIT_TOL[key == 2]
                deg = math.degrees(p)
                found = m.resolve_turns(deg, lo - tol, hi + tol, self.last_joints.get(key))
                if found is None:
                    if self.check_limits:
                        raise ConnectError(tr("log.robot.rs_out_of_range", joint=m.joint, value=m.to_joint(deg), lo=lo, hi=hi))
                    found = (0, m.to_joint(deg), 0)          # Kết nối để hiệu chỉnh mốc 0: mốc cũ sai, vẫn giữ tại chỗ
                k, joints[key], guesses = found
                if k:
                    m.zero_deg -= 360.0 * k
                    self.warning.emit("log.robot.turns_fixed", {"joint": m.joint, "k": k, "value": joints[key]})
                prev = self.last_joints.get(key)
                if guesses and (prev is None or abs(joints[key] - prev) > 90.0 / m.scale):
                    # Nhiều vị trí khả dĩ mà không có / xa vị trí lần trước (> 1/4 vòng động cơ) -> nhắc kiểm tra
                    self.warning.emit("log.robot.turns_ambiguous", {"joint": m.joint, "n": guesses, "value": joints[key]})

            # 4. Chế độ điều khiển từng khớp. Chế độ MIT chỉ cho khớp có góc động cơ trong ±720° (dải khung lệnh MIT);
            #    khớp khác (ray GX) chạy CSP
            mode_name = self.control[0]
            mit_gains = self.mit_gains
            mit_ok = {key: type2_feedback_ok(m, self.limits[key]) for key, m in self.motors.items()}
            for key, m in self.motors.items():
                modes[key] = "csp" if mode_name == "mit" and not mit_ok[key] else mode_name
                if modes[key] != mode_name:
                    self.warning.emit("log.robot.mit_fallback", {"joint": m.joint})
            self.modes = dict(modes)

            # 5. Động cơ đang giữ lực từ trước (lần trước thoát phần mềm có chọn Giữ lực) đúng chế độ, không lỗi ->
            #    tiếp quản tại chỗ, KHÔNG ngắt lực (tay máy không rơi). Các động cơ còn lại: STOP có xác nhận (đổi chế
            #    độ chỉ được khi đã dừng), kèm xoá lỗi đã chốt (vd. thấp áp lúc vừa cấp nguồn) như GUI V29 / SDK
            #    EDULITE_A3; lỗi thật sẽ báo lại khi ENABLE
            self.progress.emit(tr("log.robot.step_probe"))
            probe = {key: self._probe_running(drv, pos[key], regs, modes[key]) for key, drv in drivers.items()}
            self.took_over = {key for key, s in probe.items() if s == "ok"}
            if self.took_over:
                self.warning.emit("log.robot.takeover", {"joints": ", ".join(
                    self.motors[k].joint for k in sorted(self.took_over))})
            redo = [k for k, s in probe.items() if s in ("mode", "fault")]
            if redo:
                self.warning.emit("log.robot.takeover_redo", {"joints": ", ".join(self.motors[k].joint for k in redo)})
            others = {key: drv for key, drv in drivers.items() if key not in self.took_over}
            if others:
                self.progress.emit(tr("log.robot.step_stop"))
                errors = self._stop_all_verified(others, clear_fault=True)
                self._check(not errors, "log.robot.rs_stop_fail", motors=", ".join(errors))

            # 6. Từng động cơ: chế độ điều khiển (đọc lại) -> trần tốc độ -> HOLD tại vị trí hiện tại (đọc lại) -> ENABLE;
            #    động cơ tiếp quản: trần tốc độ -> HOLD tại vị trí hiện tại (không STOP, không ENABLE lại)
            vmax = {key: mo["max_speed_mm"] if key == 2 else mo["max_speed_deg"] for key in drivers}
            amax = {key: mo["max_acc_mm"] if key == 2 else mo["max_acc_deg"] for key in drivers}
            # Trần tốc độ (và gia tốc hồ sơ PP) trong động cơ cao hơn lệnh 20 % để động cơ bám kịp lệnh đã nội suy
            speed = {key: min(drivers[key].profile.v_max, self.motors[key].motor_speed_rad(vmax[key] * 1.2))
                     for key in drivers}
            accel = {key: self.motors[key].motor_speed_rad(amax[key] * 1.2) for key in drivers}
            for key, drv in drivers.items():
                m = self.motors[key]
                self.progress.emit(tr("log.robot.step_enable", joint=m.joint, id=m.can_id))
                if key in self.took_over:
                    pos[key] = self._take_over_motor(key, drv, speed[key], regs, modes[key], accel[key])
                else:
                    pos[key] = self._enable_motor(key, drv, speed[key], regs, modes[key], accel[key])
            joints = {key: self.motors[key].to_joint(math.degrees(p)) for key, p in pos.items()}
            label = mode_name.upper() + ("" if all(v == mode_name for v in modes.values()) else
                                         " (" + ", ".join(f"{self.motors[k].joint}: {v.upper()}"
                                                          for k, v in modes.items() if v != mode_name) + ")")
            info = f"RobStride {label} · " + ", ".join(f"{m.joint}→ID{m.can_id} {m.profile}"
                                                       for m in self.motors.values())
            self.ready.emit(info, joints)

            # 7. Vòng điều khiển
            self._running = True
            dt = CONTROL_PERIOD_S
            by_id = {m.can_id: key for key, m in self.motors.items()}
            use_type2 = {key: type2_feedback_ok(m, self.limits[key]) for key, m in self.motors.items()}
            now = time.monotonic()
            fresh = {key: now for key in drivers}
            vel_fb = {key: 0.0 for key in drivers}            # Tốc độ trục ra động cơ (rad/s)
            torque = {key: 0.0 for key in drivers}            # Mô-men trục ra động cơ (Nm)
            temp = {key: None for key in drivers}             # Nhiệt độ (°C)
            cmd = dict(joints)                                # Lệnh đang gửi (đơn vị khớp)
            cmd_vel = {key: 0.0 for key in drivers}
            err_since = {key: None for key in drivers}        # Lệch bám vượt ngưỡng từ lúc nào
            torque_since = {key: None for key in drivers}
            temp_warned = {key: False for key in drivers}
            torque_warned = {key: False for key in drivers}
            not_run = {key: 0 for key in drivers}             # Số khung Type 2 liên tiếp báo động cơ không chạy
            hot_warned = {key: False for key in drivers}      # Đã báo cảnh báo quá nhiệt của động cơ (Type 21)
            err_lim = {key: mo["follow_error_mm"] if key == 2 else mo["follow_error_deg"] for key in drivers}
            buf, rr, next_emit, next_tele = bytearray(), 0, 0.0, 0.0
            hold_reason = None
            free = set()                                      # Khớp đang mở phanh (xoay tay được)
            # Khớp mở phanh có giữ lực (release_hold_pct của riêng khớp đó > 0): vẫn bật lực ở chế độ MIT, điểm đặt
            # soft_ref (rad động cơ) bám vị trí thật trong vùng chết db = mô-men giữ / kp -> giữ được trọng lượng cánh
            # tay; đẩy tay mạnh hơn mô-men giữ thì điểm đặt đi theo tay, buông tay thì khớp đứng lại (lún tối đa db)
            soft, soft_ref = set(), {}

            def soft_frame(k, drv):
                m = self.motors[k]
                kp, kd = mit_gains[k]
                db = self._release_hold.get(k, 0.0) / 100.0 * drv.profile.t_max / max(kp, 1e-6)
                p_now = pos[k]
                ref = min(max(soft_ref[k], p_now - db), p_now + db)
                if self.clamp_limits:                         # Tới giới hạn khớp thì điểm đặt dừng lại: tay cảm thấy chặn
                    lo, hi = sorted(math.radians(m.to_motor_deg(v)) for v in self.limits[k])
                    ref = min(max(ref, lo), hi)
                soft_ref[k] = ref
                return mit_frame(drv, ref, 0.0, kp, kd, comm_motion=COMM_MOTION)

            def hold_point(k, now):
                """Điểm giữ khi dừng ngay (dừng khẩn cấp, lệch bám...): vị trí encoder đọc được cộng quãng động cơ đã đi
                kể từ lúc đọc (vận tốc × tuổi số đọc + thời gian tới khung lệnh kế tiếp) – động cơ phanh tại chỗ, không
                bị kéo ngược về vị trí cũ của số đọc (vòng vị trí loc_kp thấp sẽ kéo ngược chậm)"""
                m = self.motors[k]
                v_joint = math.degrees(vel_fb[k]) / (m.sign * m.scale)
                age = max(0.0, now - fresh[k]) + CONTROL_PERIOD_S / 2
                lo, hi = self.limits[k]
                q = m.to_joint(math.degrees(pos[k])) + v_joint * age
                return min(max(q, lo), hi) if self.clamp_limits else q

            delay = float(mo.get("target_delay_s") or 0.0)
            next_tick = time.monotonic()
            while not self._stop.is_set():
                t0 = time.monotonic()
                with self._lock:
                    target, hold, self._hold_req = self._target, self._hold_req, None
                    hist = list(self._hist) if target is not None else []
                    release, self._release_req = self._release_req, None
                    rezero, self._rezero_req = self._rezero_req, None
                    ratio, self._ratio_req = self._ratio_req, None
                    keep = self._keep_req
                    if self._resumed:
                        self._resumed, hold_reason = False, None
                if release is not None and release != free:
                    # ---- Mở / đóng phanh ----
                    self._operation_busy.set()
                    for k in sorted(release - free):
                        if self._release_hold.get(k, 0.0) > 0 and mit_ok[k]:
                            # Thả có giữ lực: khớp vẫn bật lực ở chế độ MIT. Đang chạy MIT thì chuyển ngay, không ngắt
                            # lực; chế độ khác phải STOP mới đổi được chế độ (khớp mềm ra một nhịp ngắn)
                            if modes[k] != "mit":
                                drivers[k].disable()
                                drivers[k].disable_verified()
                                pos[k] = self._enable_motor(k, drivers[k], speed[k], regs, "mit", accel[k])
                                fresh[k] = time.monotonic()
                            soft.add(k)
                            soft_ref[k] = pos[k]
                        else:                                 # Thả hoàn toàn: STOP có xác nhận
                            drivers[k].disable()
                            drivers[k].disable_verified()
                    for k in sorted(free - release):          # Bật lực lại đúng chuỗi có xác nhận, giữ tại chỗ
                        hold_at = pos[k]
                        if k in soft and modes[k] == "mit":
                            # Thả có giữ lực ở chế độ MIT: chỉ thôi thả, giữ đúng điểm đặt đang đỡ trọng lực (MIT không
                            # có khâu tích phân: lấy vị trí thật làm điểm đặt thì khớp lún thêm mô-men trọng lực / kp)
                            hold_at = soft_ref.get(k, pos[k])
                        else:
                            if k in soft:                     # Đang MIT tạm để thả: STOP rồi bật lại đúng chế độ
                                drivers[k].disable()
                                drivers[k].disable_verified()
                            pos[k] = hold_at = self._enable_motor(k, drivers[k], speed[k], regs, modes[k], accel[k])
                            fresh[k] = time.monotonic()
                        soft.discard(k)
                        soft_ref.pop(k, None)
                        cmd[k], cmd_vel[k] = self.motors[k].to_joint(math.degrees(hold_at)), 0.0
                        err_since[k], not_run[k] = None, 0
                    closed = free - release
                    free = set(release)
                    target = None
                    if closed:
                        self.held.emit(dict(cmd))              # Các trang đồng bộ về tư thế vừa bật lực
                    self._operation_busy.clear()
                if rezero:
                    # Hiệu chỉnh mốc 0: vị trí encoder hiện tại = 0 của khớp; lệnh đang gửi đổi sang mốc mới (cùng góc
                    # động cơ -> robot không chạy)
                    self._operation_busy.set()
                    zeros = {}
                    for k in rezero:
                        m = self.motors[k]
                        motor_cmd = m.to_motor_deg(cmd[k])
                        m.zero_deg = math.degrees(pos[k])
                        cmd[k], cmd_vel[k], err_since[k] = m.to_joint(motor_cmd), 0.0, None
                        zeros[k] = m.zero_deg
                    use_type2 = {key: type2_feedback_ok(m, self.limits[key]) for key, m in self.motors.items()}
                    target = None
                    self.held.emit(dict(cmd))
                    self.zero_set.emit(zeros)
                    self._operation_busy.clear()
                if ratio is not None and RAIL_KEY in drivers:
                    # Đổi tỉ số truyền ray: lệnh đang gửi giữ nguyên góc động cơ (robot không chạy), đổi ra mm theo tỉ số
                    # mới; mốc 0 là góc động cơ nên không đổi. Trần tốc độ trong động cơ ghi lại theo tỉ số mới
                    self._operation_busy.set()
                    m = self.motors[RAIL_KEY]
                    motor_cmd = m.to_motor_deg(cmd[RAIL_KEY])
                    m.scale = 360.0 / ratio
                    cmd[RAIL_KEY], cmd_vel[RAIL_KEY], err_since[RAIL_KEY] = m.to_joint(motor_cmd), 0.0, None
                    speed[RAIL_KEY] = min(drivers[RAIL_KEY].profile.v_max, m.motor_speed_rad(vmax[RAIL_KEY] * 1.2))
                    accel[RAIL_KEY] = m.motor_speed_rad(amax[RAIL_KEY] * 1.2)
                    if modes[RAIL_KEY] == "pp":
                        drivers[RAIL_KEY].write_param_float(regs["VEL_MAX"], speed[RAIL_KEY], wait=0.009)
                        drivers[RAIL_KEY].write_param_float(regs["ACC_SET"], accel[RAIL_KEY], wait=0.009)
                    elif modes[RAIL_KEY] == "csp":
                        drivers[RAIL_KEY].write_param_float(regs["LIMIT_SPD"], speed[RAIL_KEY], wait=0.009)
                    use_type2 = {key: type2_feedback_ok(mm, self.limits[key]) for key, mm in self.motors.items()}
                    target = None
                    self.held.emit(dict(cmd))
                    self.ratio_set.emit(ratio)
                    self._operation_busy.clear()
                if hold:
                    # Dừng ngay: giữ tại lệnh đang gửi, hoặc tại vị trí encoder (lệch bám / dừng khẩn cấp)
                    if hold == "actual":
                        cmd = {k: (hold_point(k, t0) if t0 - fresh[k] < FRESH_S * 3 else cmd[k]) for k in drivers}
                    cmd_vel = {k: 0.0 for k in drivers}
                    target = None
                    self.held.emit(dict(cmd))
                if target is not None and free:
                    target = {k: (cmd[k] if k in free else v) for k, v in target.items()}   # Khớp mở phanh: không ra lệnh
                if target is not None:
                    # Đích nội suy theo thời gian: giao diện gửi đích mỗi ~20 ms, luồng này chạy mỗi 50 ms (lúc nhận 2,
                    # lúc 3 bước) -> lấy đích tại (bây giờ − delay) trên chuỗi đích đã nhận: vận tốc lệnh đều, robot đi
                    # đúng quỹ đạo thời gian của mô phỏng, chỉ trễ cố định delay
                    tf = resample_target(hist, t0 - delay, target)
                    if free:
                        tf = {k: (cmd[k] if k in free else v) for k, v in tf.items()}
                    cmd, cmd_vel, done = sync_step(cmd, cmd_vel, tf, vmax, amax, dt)
                    done = done and all(tf[k] == v for k, v in target.items())
                    for k in (drivers if self.clamp_limits else ()):     # Lớp bảo vệ cuối: lệnh luôn trong giới hạn
                        lo, hi = self.limits[k]
                        if not lo <= cmd[k] <= hi:
                            cmd[k], cmd_vel[k] = min(max(cmd[k], lo), hi), 0.0
                    if done:
                        with self._lock:
                            if self._target is target:
                                self._target, self._hist = None, []
                # Gửi lệnh cho các khớp có lực mỗi chu kỳ (cả khi đứng yên) – mỗi khung cách nhau ≥ 6 ms,
                # động cơ trả khung Type 2 -> trạng thái luôn mới. CSP / PP: ghi loc_ref; MIT: khung Type 1
                with lock:
                    for k, drv in drivers.items():
                        if (k in free and k not in soft) or self._stop.is_set():
                            continue
                        if k in soft:
                            drv._write_all_locked(soft_frame(k, drv))
                            continue
                        m = self.motors[k]
                        if modes[k] == "mit":
                            # Vị trí đặt ở giữa chu kỳ (lệnh giữ nguyên 50 ms trong lúc khớp chạy với vận tốc đặt): sai số
                            # kp·(đặt − thực) dao động đều quanh 0 thay vì kéo ngược khớp ở nửa sau chu kỳ
                            ref = cmd[k] + cmd_vel[k] * dt / 2
                        else:
                            # CSP: gửi đi trước vận tốc·(1/loc_kp) bù độ trễ vòng vị trí của động cơ (đứng yên: lệnh = cmd)
                            ref = cmd[k] + cmd_vel[k] * self._lead.get(k, 0.0)
                        if self.clamp_limits:
                            ref = min(max(ref, self.limits[k][0]), self.limits[k][1])
                        rad = math.radians(m.to_motor_deg(ref))
                        if modes[k] == "mit":
                            vel = math.radians(cmd_vel[k] * m.sign * m.scale)
                            kp, kd = mit_gains[k]
                            drv._write_all_locked(mit_frame(drv, rad, vel, kp, kd, comm_motion=COMM_MOTION))
                            continue
                        data = regs["LOC_REF"].to_bytes(2, "little") + b"\0\0" + struct.pack("<f", rad)
                        drv._write_all_locked(drv._frame(COMM_WRITE_PARAM, drv.host_id, data))
                    time.sleep(0.003)                        # Chờ khung Type 2 cuối trả về
                    n = ser.in_waiting
                    if n:
                        buf.extend(ser.read(n))
                if keep and not free:
                    # Thoát phần mềm, giữ lực: mọi khớp đã có lực, lệnh giữ tại chỗ (vận tốc 0) vừa gửi xong -> thoát
                    # vòng điều khiển KHÔNG gửi STOP; động cơ tiếp tục giữ vị trí này chừng nào còn điện
                    self._kept = True
                    break
                now = time.monotonic()
                for can_id, payload in RobStrideDriver._extract_at_frames(buf):
                    ctype = (can_id >> 24) & 0x1F
                    key = by_id.get((can_id >> 8) & 0xFF)
                    if key is None or len(payload) != 8:
                        continue
                    m = self.motors[key]
                    if ctype == COMM_FAULT_REPORT:
                        # Khung báo lỗi động cơ tự gửi: có lỗi -> dừng như bit lỗi Type 2; cảnh báo quá nhiệt -> báo 1 lần
                        fault_word, warn_word = struct.unpack("<LL", bytes(payload))
                        if fault_word:
                            raise RuntimeError(tr("log.robot.rs_fault", joint=m.joint, id=m.can_id,
                                                  bits=fault_report_text(fault_word)))
                        if warn_word & 1 and not hot_warned[key]:
                            hot_warned[key] = True
                            self.warning.emit("log.robot.rs_warn_overtemp", {"joint": m.joint, "id": m.can_id})
                        continue
                    if ctype != COMM_FEEDBACK:
                        continue
                    faults = (can_id >> 16) & 0x3F
                    if faults:
                        raise RuntimeError(tr("log.robot.rs_fault", joint=m.joint, id=m.can_id, bits=fault_text(faults)))
                    # Khớp có lực mà nhiều khung liền báo không ở trạng thái chạy -> động cơ đã tự ngắt lực
                    # (robot có thể đang rơi): dừng ngay, không chờ tới khi lệch bám vượt ngưỡng
                    if key not in free or key in soft:
                        state = (can_id >> 22) & 0x03
                        not_run[key] = 0 if state == RUN_STATE_RUN else not_run[key] + 1
                        if not_run[key] >= RUN_STATE_FRAMES:
                            name = {0: tr("robot.state_reset"), 1: tr("robot.state_cali")}.get(state, str(state))
                            raise RuntimeError(tr("log.robot.rs_not_running", joint=m.joint, id=m.can_id, state=name))
                    p, v, tq, tc = parse_feedback(payload, drivers[key].profile)
                    vel_fb[key], torque[key], temp[key] = v, tq, tc
                    if use_type2[key] and (key not in free or key in soft):
                        pos[key] = p
                        fresh[key] = now
                # Khớp mở phanh hoàn toàn không trả khung Type 2 -> đọc thanh ghi 0x7019; khớp mở phanh có giữ lực trả
                # khung Type 2 (chế độ MIT). Lệnh luôn bằng vị trí thật
                for key in free:
                    if key not in soft:
                        p = drivers[key].read_position_rad()
                        if p is not None and math.isfinite(p):
                            pos[key], fresh[key] = p, time.monotonic()
                        vel_fb[key] = torque[key] = 0.0
                    cmd[key], cmd_vel[key] = self.motors[key].to_joint(math.degrees(pos[key])), 0.0
                # Động cơ quay quá ±720° (ngoài dải khung Type 2) -> đọc thanh ghi 0x7019, mỗi chu kỳ 1 động cơ
                stale = [key for key in drivers if now - fresh[key] > FRESH_S and (key not in free or key in soft)]
                if stale:
                    key = stale[rr % len(stale)]
                    rr += 1
                    p = drivers[key].read_position_rad()
                    if p is not None and math.isfinite(p):
                        pos[key] = p
                        fresh[key] = time.monotonic()
                now = time.monotonic()
                actual = {k: self.motors[k].to_joint(math.degrees(pos[k])) for k in drivers}

                # ---- Giám sát: lệch bám, nhiệt độ, mô-men ----
                stop = None
                for k in drivers:
                    m = self.motors[k]
                    err = actual[k] - cmd[k]
                    if now - fresh[k] < FRESH_S and abs(err) > err_lim[k]:
                        err_since[k] = err_since[k] or now
                        if now - err_since[k] >= mo["follow_error_time_s"] and stop is None:
                            stop = ("robot.reason_follow", {"joint": m.joint, "err": err,
                                                            "unit": "mm" if k == 2 else "°", "lim": err_lim[k]})
                    else:
                        err_since[k] = None
                    if temp[k] is not None:
                        if temp[k] >= mo["temp_stop_c"] and stop is None:
                            stop = ("robot.reason_overheat", {"joint": m.joint, "temp": temp[k], "lim": mo["temp_stop_c"]})
                        if temp[k] >= mo["temp_warn_c"] and not temp_warned[k]:
                            temp_warned[k] = True
                            self.warning.emit("log.robot.temp_warn", {"joint": m.joint, "temp": temp[k],
                                                                      "lim": mo["temp_warn_c"]})
                        elif temp[k] < mo["temp_warn_c"] - TEMP_HYSTERESIS_C:
                            temp_warned[k] = False
                    t_max = drivers[k].profile.t_max
                    if abs(torque[k]) >= mo["torque_warn_ratio"] * t_max:
                        torque_since[k] = torque_since[k] or now
                        if now - torque_since[k] >= TORQUE_WARN_TIME_S and not torque_warned[k]:
                            torque_warned[k] = True
                            self.warning.emit("log.robot.torque_warn", {"joint": m.joint, "torque": torque[k],
                                                                        "pct": abs(torque[k]) / t_max * 100})
                    else:
                        torque_since[k] = None
                        torque_warned[k] = False
                if stop is not None and hold_reason != stop[0]:
                    # Tự giữ ngay tại vị trí thực tế (không chờ giao diện) rồi báo lên để khóa như va chạm
                    hold_reason = stop[0]
                    cmd = {k: hold_point(k, now) if now - fresh[k] < FRESH_S * 3 else cmd[k] for k in drivers}
                    cmd_vel = {k: 0.0 for k in drivers}
                    with self._lock:
                        self._target, self._hist, self._blocked = None, [], True
                    err_since = {k: None for k in drivers}
                    self.held.emit(dict(cmd))
                    self.safety_stop.emit(*stop)

                if now >= next_emit and all(now - fresh[k] < FEEDBACK_MAX_AGE_S for k in drivers):
                    next_emit = now + FEEDBACK_EMIT_S
                    self.feedback.emit(dict(actual))
                if now >= next_tele:
                    next_tele = now + TELEMETRY_EMIT_S
                    tele = {}
                    for k in drivers:
                        m, prof = self.motors[k], drivers[k].profile
                        tele[k] = {"pos": actual[k], "cmd": cmd[k], "err": actual[k] - cmd[k], "lim": err_lim[k],
                                   "vel": math.degrees(vel_fb[k]) / (m.sign * m.scale),
                                   "torque": torque[k], "torque_pct": abs(torque[k]) / prof.t_max * 100,
                                   "temp": temp[k], "fresh": now - fresh[k] < FEEDBACK_MAX_AGE_S, "free": k in free}
                    self.telemetry.emit(tele)
                # Giữ nhịp đều CONTROL_PERIOD_S; chu kỳ bị trễ (đọc thanh ghi) thì bắt nhịp lại, không dồn lệnh
                next_tick = max(next_tick + dt, time.monotonic())
                self._stop.wait(max(0.0, next_tick - time.monotonic()))
        except ConnectError as ex:
            if not self._stop.is_set() and str(ex):
                self.failed.emit(str(ex))
        except Exception as ex:
            if not self._stop.is_set():
                self.failed.emit(f"{type(ex).__name__}: {ex}" if not isinstance(ex, RuntimeError) else str(ex))
        finally:
            # Ngắt lực cả 7 động cơ (gửi STOP cho tất cả trước, rồi mới chờ xác nhận) và đóng cổng. Thoát phần mềm có
            # chọn Giữ lực: không STOP, không đổi chế độ / hệ số – động cơ giữ nguyên lệnh cuối
            self._running = False
            if drivers and not self._kept:
                try:
                    self._stop_all_verified(drivers)
                    self._restore_loc_kp(drivers)
                    for k, v in modes.items():       # Trả động cơ về CSP (chế độ GUI nhóm động cơ và lần kết nối sau dùng)
                        if v != "csp" or k in soft:
                            drivers[k].write_param_u8(regs["RUN_MODE"], regs["MODES"]["csp"], wait=0.009)
                except Exception:
                    pass
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

# =====================================================================
# ĐỌC ENCODER KHÔNG CẤP LỰC (hiệu chỉnh góc 0 ở trang Setting)
#   Chỉ đọc thanh ghi vị trí 0x7019 của 7 động cơ, KHÔNG đổi chế độ, KHÔNG bật lực -> robot xoay tay được.
#   Phát góc encoder thô (độ, trục ra động cơ); trang Setting tự đổi sang giá trị khớp theo config/motor_config.json
# =====================================================================
CALIB_READ_PERIOD_S = 0.2       # Đọc 5 lần/giây
CALIB_KEEP_S = 1.0              # Bus mất khung: giữ giá trị đọc được gần nhất trong 1 s trước khi báo "không trả lời"

class EncoderReader(QObject):
    reading = pyqtSignal(dict)      # {khoá khớp: góc encoder (°) hoặc None nếu động cơ không trả lời}
    released = pyqtSignal(list)     # Khớp CHƯA xác nhận ngắt lực (STOP); rỗng = cả 7 động cơ đã thả, xoay tay được
    failed = pyqtSignal(str)

    def __init__(self, serial_factory=_pyserial_factory, config_path=None, parent=None):
        super().__init__(parent)
        self._factory = serial_factory
        self._config_path = config_path
        self._stop = threading.Event()
        self._thread = None

    def start(self, port, baud):
        """Mở cổng và bắt đầu đọc; trả về (True, "") hoặc (False, lý do)"""
        from hardware.motor_config import load_motor_config, MotorConfigError
        try:
            from hardware import robstride_driver_v0  # noqa: F401  (cần pyserial)
        except ImportError as ex:
            return False, tr("log.robot.rs_no_pyserial", err=ex)
        try:
            _, motors = load_motor_config(path=self._config_path)
        except MotorConfigError as ex:
            return False, str(ex)
        self._thread = threading.Thread(target=self._run, args=(port, baud, motors), daemon=True)
        self._thread.start()
        return True, ""

    def stop(self, wait=False):
        """Dừng đọc: luồng tự đóng cổng; không chặn giao diện (wait=True khi đóng phần mềm)"""
        self._stop.set()
        if wait and self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=3.0)

    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()

    def _stop_verified(self, drv, retries=VERIFY_ATTEMPTS):
        """STOP có xác nhận (động cơ trả trạng thái Reset); True = động cơ đã ngắt lực"""
        if self._stop.is_set():
            return True
        try:
            return bool(drv.disable_verified(retries=retries))
        except Exception:
            return False

    def _run(self, port, baud, motors):
        from hardware.robstride_driver_v0 import RobStrideDriver, PROFILE_RS00, PROFILE_EL05, REG_MECH_POS
        profiles = {"RS00": PROFILE_RS00, "EL05": PROFILE_EL05}
        lock = threading.Lock()
        ser = None
        try:
            try:
                ser = self._factory(port, baud)      # Mở cổng ở luồng này: cổng lỗi không làm đứng giao diện
            except Exception as ex:
                if not self._stop.is_set():
                    self.failed.emit(tr("log.robot.rs_port_fail", port=port, err=ex))
                return
            drivers = {key: RobStrideDriver(port=None, profile=profiles[m.profile], motor_id=m.can_id,
                                            _shared_ser=ser, _shared_lock=lock) for key, m in motors.items()}
            drivers[JOINT_IDS[0]]._send_raw(b"AT+AT\r\n", wait=0.05)
            self._stop.wait(ADAPTER_SETTLE_S)                # Chờ bộ chuyển USB-CAN sẵn sàng
            with lock:
                ser.reset_input_buffer()
            # Ngắt lực cả 7 động cơ (STOP có xác nhận) để xoay tay được: động cơ có thể vẫn đang giữ lực
            # (phần mềm bị tắt ngang / rút cáp khi đang kết nối, hoặc vừa bật lực bằng GUI nhóm động cơ)
            for drv in drivers.values():
                drv.disable()
            holding = [key for key, drv in drivers.items() if not self._stop_verified(drv)]
            self.released.emit(holding)
            last = {}                                        # {khoá: (góc °, thời điểm đọc được)}
            while not self._stop.is_set():
                t0 = time.monotonic()
                if holding:                                  # Chưa xác nhận ngắt lực -> gửi STOP lại mỗi vòng đọc
                    still = [key for key in holding if not self._stop_verified(drivers[key], retries=1)]
                    if still != holding:
                        holding = still
                        self.released.emit(holding)
                values = {}
                for key, drv in drivers.items():
                    p = None
                    for _ in range(2):                       # Bus hay mất khung: hỏi lại 1 lần
                        p = drv.read_param(REG_MECH_POS, timeout=CONNECT_READ_TIMEOUT_S)
                        if p is not None or self._stop.is_set():
                            break
                    now = time.monotonic()
                    if p is not None and math.isfinite(p):
                        last[key] = (math.degrees(p), now)
                    old = last.get(key)
                    values[key] = old[0] if old and now - old[1] <= CALIB_KEEP_S else None
                if self._stop.is_set():
                    break
                self.reading.emit(values)
                self._stop.wait(max(0.0, CALIB_READ_PERIOD_S - (time.monotonic() - t0)))
        except Exception as ex:
            if not self._stop.is_set():
                self.failed.emit(f"{type(ex).__name__}: {ex}")
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

# =====================================================================
# CẦU NỐI CHUNG
# =====================================================================
class RobotLink(QObject):
    """Trạng thái: 'sim' (mô phỏng) | 'connecting' (đang kết nối) | 'real' (đang điều khiển robot thật)"""
    state_changed = pyqtSignal(str)
    actual_pose = pyqtSignal(dict)      # Vị trí thực tế lúc vừa kết nối / lúc dừng giữ vị trí -> các trang đồng bộ theo
    feedback = pyqtSignal(dict)         # Vị trí thực tế nhận được trong lúc chạy
    telemetry = pyqtSignal(dict)        # Trạng thái 7 động cơ (vị trí, lệch bám, tốc độ, mô-men, nhiệt độ)
    lost = pyqtSignal(str)              # Mất kết nối / không kết nối được (lý do) -> đang ở mô phỏng
    progress = pyqtSignal(str)          # Bước kết nối đang làm (mở cổng, đọc encoder, STOP, bật lực từng động cơ)
    brake_changed = pyqtSignal(object)  # Tập khớp đang mở phanh (rỗng = mọi khớp có lực)
    calib_changed = pyqtSignal(object)  # Tập khớp đang hiệu chỉnh mốc 0; None = đã xong / huỷ
    zero_saved = pyqtSignal(dict)       # {khớp: zero_deg mới} vừa lưu vào config/motor_config.json
    rail_ratio_saved = pyqtSignal(float, float)  # Tỉ số truyền ray GX (mm / vòng) cũ, mới vừa lưu vào config/motor_config.json

    def __init__(self, backend_factory=RobStrideBackend, parent=None):
        super().__init__(parent)
        self.log = get_logger("Robot")
        self._backend_factory = backend_factory
        self.backend = None
        self.state = "sim"
        self.port, self.baud = "", DEFAULT_BAUD
        self.info = ""
        self.last_feedback = None
        self.last_telemetry = None
        self._last_feedback_time = 0.0
        self._target = None             # Góc khớp phần mềm muốn robot tới (luồng điều khiển nội suy tới đó)
        self.released = set()           # Khớp đang mở phanh (thả lực để kéo tay)
        self.calibrating = None         # Khớp đang hiệu chỉnh mốc 0 (trang Move); None = không hiệu chỉnh
        self._calib_target = None
        self._calib_connect = False     # Kết nối được mở riêng để hiệu chỉnh mốc 0
        self._ratio_old = None          # Tỉ số truyền ray trước khi đổi (chờ luồng điều khiển áp dụng)
        self.config_path = None         # config/motor_config.json dùng khi đang mô phỏng (None = file của phần mềm)
        self._drag_armed = False        # Kéo tay: đã qua 1 tư thế an toàn -> chạm vùng va chạm thì khóa
        self._last_saved = 0.0
        self._watchdog = QTimer(self)
        self._watchdog.setInterval(250)
        self._watchdog.timeout.connect(self._check_feedback)
        self._connect_started = 0.0
        self._closing = None            # Backend vừa ngắt, luồng nền còn đang ngắt lực / đóng cổng
        from kinematics.collision import collision_guard
        collision_guard().lock_changed.connect(self._on_collision_lock)

    def _on_collision_lock(self, locked):
        """Khóa (va chạm, dừng khẩn cấp, lệch bám...): dừng ngay, động cơ vẫn có lực -> khóa cứng tại chỗ.
        Mở khóa: luồng điều khiển nhận lệnh trở lại"""
        if self.backend is None or self.state != "real":
            return
        if locked:
            self._set_released(set())       # hold() trong luồng điều khiển tự bật lực lại các khớp mở phanh
            self.backend.hold(at_actual=False)
        else:
            self.backend.resume()

    @property
    def is_real(self):
        return self.state == "real"

    def robot_pose(self):
        """Tư thế robot thật đang được giữ (đích gần nhất, hoặc vị trí encoder); None nếu chưa kết nối"""
        if self.state != "real":
            return None
        return dict(self._target or self.last_feedback)

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.state_changed.emit(state)

    # ---------------- kết nối ----------------
    def connect_robot(self, port, baud=DEFAULT_BAUD, calibrate=False):
        """Mở kết nối tới 7 động cơ; trả về False nếu không mở được (kết quả cuối báo qua state_changed / lost).
        calibrate=True: kết nối để hiệu chỉnh mốc 0 – khớp ngoài giới hạn (mốc cũ sai) vẫn được bật lực giữ tại chỗ"""
        if self.state != "sim":
            return False
        if self._closing is not None and self._closing.is_alive():
            # Lần kết nối trước vẫn đang ngắt lực / đóng cổng ở nền -> báo, không chờ (không treo giao diện)
            self.lost.emit(tr("log.robot.busy_closing"))
            return False
        self.port, self.baud = port, int(baud)
        self.log.info(tr("log.robot.connect_try", port=port, baud=self.baud))
        try:
            backend = self._backend_factory()
            backend.last_joints = load_last_joints()
            backend.check_limits = not calibrate
            backend.zero_set.connect(lambda zeros, b=backend: self._on_zero_set(b, zeros))
            backend.ratio_set.connect(lambda ratio, b=backend: self._on_ratio_set(b, ratio))
            backend.ready.connect(lambda info, q, b=backend: self._on_ready(b, info, q))
            backend.progress.connect(lambda text, b=backend: b is self.backend and self.progress.emit(text))
            backend.feedback.connect(lambda q, b=backend: self._on_feedback(b, q))
            backend.telemetry.connect(lambda t, b=backend: self._on_telemetry(b, t))
            backend.held.connect(lambda q, b=backend: self._on_held(b, q))
            backend.safety_stop.connect(lambda key, kw, b=backend: self._on_safety_stop(b, key, kw))
            backend.warning.connect(lambda key, kw, b=backend: b is self.backend and self.log.warning(tr(key, **kw)))
            backend.failed.connect(lambda reason, b=backend: b is self.backend and self.disconnect_robot(reason))
            ok, err = backend.open(port, self.baud)
        except Exception as ex:      # Lỗi bất ngờ khi tạo / mở kết nối -> coi như không kết nối được, ở lại mô phỏng
            ok, err = False, f"{type(ex).__name__}: {ex}"
        if not ok:
            self.log.warning(tr("log.robot.connect_fail", port=port, err=err))
            self.lost.emit(err)
            return False
        self.backend = backend
        self._calib_connect = bool(calibrate)
        self.last_feedback = self.last_telemetry = None
        self._connect_started = time.monotonic()
        self._set_state("connecting")
        self._watchdog.start()
        return True

    def disconnect_robot(self, reason=None, wait=False, keep_torque=False):
        """Ngắt kết nối (ngắt lực cả 7 động cơ) và quay về mô phỏng; wait=True khi đóng phần mềm.
        keep_torque=True (thoát phần mềm, chọn Giữ lực): động cơ giữ lực tại chỗ, lần kết nối sau tiếp quản không nhả"""
        if self.backend is None:
            self._set_state("sim")
            return
        was = self.state
        self._watchdog.stop()
        if was == "real" and self.last_feedback:
            save_last_joints(self.last_feedback)
        backend, self.backend = self.backend, None
        # Không chặn giao diện: luồng nền tự ngắt lực rồi đóng cổng (giữ lực: chờ luồng gửi lệnh giữ tại chỗ rồi thoát)
        backend.close(wait=wait, keep_torque=keep_torque and was == "real")
        if was == "real" and keep_torque:
            if getattr(backend, "kept_torque", False):
                self.log.warning(tr("log.robot.kept_torque", port=self.port))
            else:
                self.log.warning(tr("log.robot.keep_failed"))
        self._closing = backend
        self._target = None
        self.last_telemetry = None
        self._set_released(set())
        self._calib_connect = False
        if self.calibrating is not None:
            self.calibrating = self._calib_target = None
            self.calib_changed.emit(None)
        if reason:
            self.log.warning(tr("log.robot.connect_failed" if was == "connecting" else "log.robot.lost", reason=reason))
            self.lost.emit(reason)
        elif was != "sim" and not keep_torque:
            self.log.info(tr("log.robot.disconnected", port=self.port))
        self._set_state("sim")

    def _on_ready(self, backend, info, q):
        if backend is not self.backend or self.state != "connecting":
            return
        # Vị trí thực tế đầu tiên: lấy làm tư thế hiện tại rồi mới cho phép gửi lệnh
        self.info = info
        self.last_feedback = dict(q)
        self._last_feedback_time = time.monotonic()
        self._target = dict(q)
        self.log.info(tr("log.robot.connected", port=self.port, info=info, joints=fmt_joint_values(q)))
        self.actual_pose.emit(dict(q))
        self._set_state("real")
        from kinematics.collision import collision_guard
        if collision_guard().locked:
            backend.hold()                  # Đang khóa từ trước khi kết nối -> giữ yên tới khi Mở khóa

    def _on_feedback(self, backend, q):
        if backend is not self.backend:
            return
        self.last_feedback = dict(q)
        self._last_feedback_time = now = time.monotonic()
        if now - self._last_saved > LAST_POSE_SAVE_S:
            self._last_saved = now
            save_last_joints(q)             # Dùng để chọn số vòng động cơ ở lần kết nối sau (sau khi tắt nguồn)
        self.feedback.emit(dict(q))
        if self.released:
            # Đang mở phanh: người dùng kéo tay robot -> mô hình 3D các trang chạy theo encoder
            self._target = dict(q)
            self.actual_pose.emit(dict(q))
            self._check_drag_collision(q)

    def _check_drag_collision(self, q):
        """Kéo tay vào vùng va chạm (các khâu / sàn gần hơn khoảng cách an toàn) -> bật lực giữ ngay tại chỗ và khóa.
        Chỉ khóa khi vừa đi từ tư thế an toàn vào vùng va chạm: bắt đầu kéo trong vùng va chạm thì vẫn kéo ra được"""
        from kinematics.collision import collision_guard, describe
        guard = collision_guard()
        if guard.locked or not guard.enabled:
            return
        hits = guard.check(q)
        if not hits:
            self._drag_armed = True
        elif self._drag_armed:
            self._drag_armed = False
            self.log.warning(tr("log.robot.drag_collision", parts=describe(hits)))
            guard.lock(hits)                # -> _on_collision_lock: đóng phanh, giữ tại vị trí hiện tại

    def _on_telemetry(self, backend, t):
        if backend is self.backend:
            self.last_telemetry = t
            self.telemetry.emit(t)

    def _on_held(self, backend, q):
        """Luồng điều khiển đã dừng và giữ tại q -> các trang hiển thị đúng tư thế robot đang đứng"""
        if backend is not self.backend or self.state != "real":
            return
        self._target = dict(q)
        if self.calibrating is not None:
            self._calib_target = dict(q)
        self.actual_pose.emit(dict(q))

    def _on_safety_stop(self, backend, key, kwargs):
        """Lệch bám / quá nhiệt: luồng điều khiển đã tự giữ vị trí thực tế -> khóa như va chạm (chờ Mở khóa)"""
        if backend is not self.backend:
            return
        from kinematics.collision import collision_guard
        collision_guard().lock_reason(key, **kwargs)

    def _set_released(self, keys):
        keys = set(keys)
        if keys != self.released:
            self.released = keys
            self.brake_changed.emit(set(keys))

    def set_brake_release(self, keys):
        """MỞ PHANH: thả lực các khớp trong keys để kéo tay robot (khớp khác vẫn giữ lực); keys rỗng -> đóng phanh,
        bật lực lại giữ ngay tại vị trí mới. Chỉ khi đang chạy robot thật và không bị khóa. Trả về True nếu đã áp dụng"""
        from kinematics.collision import collision_guard
        keys = {k for k in keys if k in JOINT_IDS}
        if self.state != "real" or self.backend is None or (keys and collision_guard().locked):
            return False
        if keys == self.released:
            return True
        self.backend.release(keys)
        if keys:
            if not self.released:
                self._drag_armed = False    # Lần mở phanh mới: chờ 1 tư thế an toàn rồi mới canh va chạm
            self.log.warning(tr("log.robot.brake_open", joints=", ".join(joint_name(k) for k in sorted(keys))))
        else:
            self.log.info(tr("log.robot.brake_close"))
        self._set_released(keys)
        return True

    # ---------------- hiệu chỉnh mốc 0 (trang Move) ----------------
    def begin_calib(self, keys):
        """Bắt đầu hiệu chỉnh mốc 0 cho các khớp keys: chỉ các khớp này được dịch bằng calib_jog (tương đối, không
        kẹp giới hạn, không kiểm tra va chạm vì mốc cũ có thể sai); lệnh từ các trang bị bỏ qua. True nếu bắt đầu được"""
        if self.state != "real" or self.backend is None or not keys:
            return False
        self.calibrating = set(keys)
        self._calib_target = dict(self.robot_pose())
        self.backend.clamp_limits = False
        self.log.info(tr("log.robot.calib_start", joints=", ".join(joint_name(k) for k in sorted(keys))))
        self.calib_changed.emit(set(keys))
        return True

    def calib_jog(self, key, delta):
        """Dịch khớp đang hiệu chỉnh thêm delta (° hoặc mm, theo mốc cũ) – chỉ khi không khóa, không thả động cơ"""
        from kinematics.collision import collision_guard
        if self.calibrating is None or key not in self.calibrating or self.backend is None \
                or collision_guard().locked or self.released:
            return False
        self._calib_target[key] += delta
        self._target = dict(self._calib_target)
        self.backend.send_joints(dict(self._calib_target))
        return True

    def apply_zero(self):
        """OK: vị trí encoder hiện tại của các khớp đang hiệu chỉnh thành mốc 0 (lưu vào config/motor_config.json)"""
        if self.calibrating is None or self.backend is None:
            return False
        self.backend.rezero(sorted(self.calibrating))
        return True

    def _on_zero_set(self, backend, zeros):
        if backend is not self.backend:
            return
        from hardware.motor_config import save_zero_offsets
        try:
            save_zero_offsets(zeros, path=backend._config_path)
            self.log.info(tr("log.robot.calib_saved", joints=", ".join(f"{joint_name(k)}: {v:.2f}°" for k, v in sorted(zeros.items()))))
        except (OSError, ValueError) as ex:
            self.log.error(tr("log.robot.calib_save_fail", err=ex))
        self.zero_saved.emit(dict(zeros))
        self.end_calib()

    def end_calib(self):
        """Kết thúc hiệu chỉnh mốc 0 (OK xong hoặc CANCEL). Kết nối mở riêng để hiệu chỉnh mà còn khớp ngoài giới hạn
        -> ngắt kết nối (chưa chạy bình thường được)"""
        if self.calibrating is None:
            return
        self.calibrating = self._calib_target = None
        if self.backend is not None:
            self.backend.clamp_limits = True
        self.calib_changed.emit(None)
        if self._calib_connect and self.state == "real":
            self._calib_connect = False
            from kinematics.joint_limits import joint_limits
            q, limits = self.robot_pose(), joint_limits().limits()
            out = [joint_name(k) for k in JOINT_IDS if not limits[k][0] - 5.0 <= q[k] <= limits[k][1] + 5.0]
            if out:
                self.disconnect_robot(tr("log.robot.calib_out_of_range", joints=", ".join(out)))

    # ---------------- chế độ điều khiển động cơ ----------------
    def control_mode(self):
        """(chế độ, Kp trung bình, Kd trung bình), để tương thích với phần thông tin cũ."""
        if self.backend is not None and getattr(self.backend, "control", None):
            return self.backend.control
        from hardware.motor_config import load_control_mode
        return load_control_mode(path=self.config_path)

    def mit_gains(self):
        """{khóa khớp GX/J1..J6: (Kp, Kd)} đang dùng hoặc đã lưu cho lần kết nối kế tiếp."""
        if self.backend is not None and getattr(self.backend, "mit_gains", None):
            return dict(self.backend.mit_gains)
        from hardware.motor_config import load_mit_gains
        return load_mit_gains(path=self.config_path)

    def set_control_mode(self, mode, kp, kd):
        """Lưu chế độ và Kp/Kd riêng từng khớp – chỉ khi đang mô phỏng, áp dụng từ lần kết nối sau."""
        from hardware.motor_config import save_control_mode, CONTROL_MODE_TEXT
        if self.state != "sim":
            return "settings.motor_mode_locked", {}
        current_mode, current_gains = self.control_mode()[0], self.mit_gains()
        kp_values = kp if isinstance(kp, dict) else {k: kp for k in current_gains}
        kd_values = kd if isinstance(kd, dict) else {k: kd for k in current_gains}
        if mode == current_mode and all(
                abs(float(kp_values.get(k, pair[0])) - pair[0]) < 1e-9
                and abs(float(kd_values.get(k, pair[1])) - pair[1]) < 1e-9
                for k, pair in current_gains.items()):
            return None
        try:
            save_control_mode(mode, kp, kd, path=self.config_path)
        except (OSError, ValueError, KeyError) as ex:
            self.log.error(tr("log.robot.mode_save_fail", err=ex))
            return "settings.motor_mode_save_fail", {"err": ex}
        gains = self.mit_gains()
        summary = ", ".join(f"{joint_name(k)} {pair[0]:g}/{pair[1]:g}" for k, pair in gains.items())
        self.log.info(tr("log.robot.mode_saved", mode=tr(CONTROL_MODE_TEXT[mode]), gains=summary))
        return None

    # ---------------- mức giữ lực khi thả động cơ ----------------
    def release_hold_pct(self):
        """{khớp J1..J6: % mô-men tối đa giữ lại khi được thả}: của kết nối đang chạy, hoặc trong
        config/motor_config.json"""
        from hardware.motor_config import load_motion_limits, RELEASE_HOLD_JOINTS
        if self.backend is not None and hasattr(self.backend, "set_release_hold"):
            return {k: self.backend._release_hold.get(k, 0.0) for k in RELEASE_HOLD_JOINTS}
        return load_motion_limits(path=self.config_path)["release_hold_pct"]

    def set_release_hold(self, key, pct):
        """Lưu % mô-men giữ khi thả động cơ của 1 khớp (motion.release_hold_pct.Jn); đang chạy robot thật thì áp dụng
        ngay. Trả về None nếu đã lưu, hoặc (khoá thông báo lỗi, tham số)"""
        from hardware.motor_config import save_release_hold, RELEASE_HOLD_RANGE
        pct = min(max(float(pct), RELEASE_HOLD_RANGE[0]), RELEASE_HOLD_RANGE[1])
        old = self.release_hold_pct().get(key)
        if old is None or abs(pct - old) < 1e-9:
            return None
        try:
            save_release_hold({key: pct}, path=self.config_path)
        except (OSError, ValueError, KeyError, TypeError) as ex:
            self.log.error(tr("log.robot.release_hold_fail", err=ex))
            return "settings.release_hold_fail", {"err": ex}
        if self.backend is not None and hasattr(self.backend, "set_release_hold"):
            self.backend.set_release_hold({key: pct})
        self.log.info(tr("log.robot.release_hold_saved", joint=joint_name(key), old=old, pct=pct))
        return None

    # ---------------- tỉ số truyền ray GX ----------------
    def rail_mm_per_rev(self):
        """Tỉ số truyền ray đang dùng (mm / vòng trục ra động cơ): của kết nối đang chạy, hoặc trong
        config/motor_config.json khi đang mô phỏng. Đọc file lỗi -> MotorConfigError"""
        if self.backend is not None and RAIL_KEY in self.backend.motors:
            return self.backend.motors[RAIL_KEY].mm_per_rev
        from hardware.motor_config import load_motor_config
        return load_motor_config(path=self.config_path)[1][RAIL_KEY].mm_per_rev

    def apply_rail_ratio(self, mm_per_rev):
        """Đổi tỉ số truyền ray GX. Đang chạy robot thật: luồng điều khiển áp dụng ngay (động cơ đứng yên, giá trị mm của
        vị trí hiện tại đổi theo tỉ số mới) rồi lưu vào config/motor_config.json; mô phỏng: chỉ lưu (lần kết nối sau
        dùng). Kết quả báo qua rail_ratio_saved. Trả về None nếu đã nhận, hoặc (khoá thông báo lỗi, tham số)"""
        from hardware.motor_config import load_motor_config, save_rail_ratio, MotorConfigError
        from kinematics.collision import collision_guard
        from kinematics.joint_limits import joint_limits
        mm_per_rev = float(mm_per_rev)
        if self.state == "connecting" or (self.state == "real" and self.backend is None):
            return "settings.ratio_busy", {}
        if self.state == "real":
            if collision_guard().locked or self.released or self.calibrating is not None:
                return "settings.ratio_busy", {}
            old = self.backend.motors[RAIL_KEY].mm_per_rev
            # Vị trí ray hiện tại quy theo tỉ số mới phải còn trong giới hạn: lệnh ngoài giới hạn bị kẹp lại -> robot sẽ chạy
            new_mm = self.robot_pose()[RAIL_KEY] * mm_per_rev / old
            lo, hi = joint_limits().limits()[RAIL_KEY]
            if not lo <= new_mm <= hi:
                return "settings.ratio_out_of_range", {"value": new_mm, "lo": lo, "hi": hi}
            self._ratio_old = old
            self.backend.set_rail_ratio(mm_per_rev)
            return None
        try:
            old = load_motor_config(path=self.config_path)[1][RAIL_KEY].mm_per_rev
            save_rail_ratio(mm_per_rev, path=self.config_path)
        except (OSError, ValueError, KeyError, MotorConfigError) as ex:
            self.log.error(tr("log.robot.ratio_save_fail", err=ex))
            return "settings.ratio_save_fail", {"err": ex}
        self.log.info(tr("log.robot.ratio_saved", old=old, new=mm_per_rev))
        self.rail_ratio_saved.emit(old, mm_per_rev)
        return None

    def _on_ratio_set(self, backend, ratio):
        """Luồng điều khiển đã đổi tỉ số truyền ray -> lưu vào config/motor_config.json"""
        if backend is not self.backend:
            return
        from hardware.motor_config import save_rail_ratio
        old = self._ratio_old if self._ratio_old is not None else ratio
        try:
            save_rail_ratio(ratio, path=backend._config_path)
            self.log.info(tr("log.robot.ratio_saved", old=old, new=ratio))
        except (OSError, ValueError, KeyError) as ex:
            self.log.error(tr("log.robot.ratio_save_fail", err=ex))
        self._ratio_old = None
        self.rail_ratio_saved.emit(old, ratio)

    def emergency_stop(self):
        """Nút DỪNG KHẨN CẤP (phím Esc): robot thật dừng ngay tại vị trí thực tế, giữ lực; khóa tới khi Mở khóa"""
        from kinematics.collision import collision_guard
        if self.backend is not None and self.state == "real":
            self.backend.hold(at_actual=True)
        collision_guard().lock_reason("robot.reason_estop")

    # ---------------- gửi lệnh ----------------
    def command(self, q):
        """Tư thế phần mềm vừa đổi (gọi từ trang đang điều khiển robot); chỉ có tác dụng khi đang chạy robot thật"""
        if self.state != "real" or self.backend is None:
            return
        from kinematics.collision import collision_guard
        if collision_guard().locked or self.released or self.calibrating is not None:
            return              # Đang khóa / thả động cơ / hiệu chỉnh mốc 0: không nhận lệnh từ các trang
        # Lớp bảo vệ cuối: không bao giờ gửi góc nằm ngoài giới hạn khớp đang áp dụng
        from kinematics.joint_limits import joint_limits
        target = joint_limits().clamp({i: float(q[i]) for i in JOINT_IDS})
        if target != self._target:
            # Đích nhảy xa: động cơ thật đi qua các tư thế trung gian mà trang chưa kiểm tra -> kiểm tra cả đường đi
            prev = self._target or self.last_feedback
            hits = collision_guard().path_hits(prev, target) if prev else []
            if hits:
                self.log.warning(tr("log.robot.path_collision"))
                collision_guard().lock(hits)        # -> robot giữ tại chỗ, các trang về tư thế robot đang đứng
                return
            self._target = target
            self.backend.send_joints(target)

    def _check_feedback(self):
        now = time.monotonic()
        if self.state == "connecting":
            timeout = self.backend.handshake_timeout_s
            if now - self._connect_started > timeout:
                self.disconnect_robot(tr("log.robot.no_handshake", s=timeout))
        elif self.state == "real":
            # Mode/enable/STOP/zero/ratio transactions wait synchronously for bounded CAN ACKs
            # inside the sole serial worker. Do not close COM because this expected transaction
            # temporarily pauses periodic position feedback; the worker reports transaction errors
            # through failed(), and the normal feedback timeout resumes immediately afterward.
            if self.backend is not None and self.backend._operation_busy.is_set():
                self._last_feedback_time = now
            elif now - self._last_feedback_time > FEEDBACK_TIMEOUT_S:
                self.disconnect_robot(tr("log.robot.no_feedback", s=FEEDBACK_TIMEOUT_S))

_link = None

def robot_link():
    """1 kết nối robot dùng chung cho toàn phần mềm"""
    global _link
    if _link is None:
        _link = RobotLink()
    return _link
