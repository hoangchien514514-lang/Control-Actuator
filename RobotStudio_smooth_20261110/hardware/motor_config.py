import json
import math
import re
from core.app_paths import resource_path

# ==========================================
# CẤU HÌNH 7 ĐỘNG CƠ ROBSTRIDE (config/motor_config.json)
#   Khớp phần mềm (GX = khoá 2, J1..J6 = khoá 3..8)  <->  động cơ trên bus CAN (can_id)
#   Đổi đơn vị (góc encoder tính ở trục ra động cơ, đơn vị độ):
#     khớp quay : motor_deg = zero_deg + sign * ratio * joint_deg
#     ray GX    : motor_deg = zero_deg + sign * joint_mm * 360 / mm_per_rev
#   Chiều quay, nhìn thẳng vào mặt trục ra (mặt bích quay) của động cơ:
#     direction (từng khớp): chiều trục ra quay khi khớp quay theo chiều dương của mô hình 3D (giá trị khớp tăng):
#                            1 = thuận chiều kim đồng hồ, 0 = ngược chiều kim đồng hồ
#     encoder_positive (đầu file): chiều trục ra quay thì góc encoder TĂNG: "ccw" hoặc "cw". Tài liệu hãng không ghi rõ
#                            -> kiểm tra 1 lần bằng cột "Đang quay" ở Setting -> Hiệu chỉnh (đọc encoder không cấp lực)
#     sign = (+1 nếu direction = 1, −1 nếu 0) × (+1 nếu encoder_positive = "cw", −1 nếu "ccw")
#   File kiểu cũ (chưa có encoder_positive): direction = 1 / −1 chính là sign (vẫn đọc được, chạy y như trước)
# ==========================================

CONFIG_FILE = "config/motor_config.json"
JOINT_KEYS = {"GX": 2, **{f"J{i - 2}": i for i in range(3, 9)}}   # "GX" -> 2, "J1" -> 3 ... "J6" -> 8
PROFILES = ("RS00", "EL05")
TYPE2_RANGE_DEG = math.degrees(12.57)                    # Khung phản hồi Type 2 mã hoá vị trí trong ±4π rad (±720°)
# Sau khi tắt / bật nguồn, động cơ RobStride chỉ nhớ góc trong 1 vòng (0..360°, hoặc −180..180° nếu zero_sta = 1;
# tài liệu giao thức của hãng): số vòng đã quay trước đó bị mất. Góc đọc được nằm ngoài dải này -> động cơ chưa
# tắt nguồn từ lần quay trước, số vòng còn nguyên
SINGLE_TURN_DEG = (-180.0, 360.0)
# Hiệu chỉnh tỉ số truyền ray GX (mm_per_rev) bằng đo thực tế
RAIL_CALIB_MIN_MM = 50.0        # Quãng ray tối thiểu phải chạy để đo đủ chính xác (mm)
RAIL_RATIO_MAX_CHANGE = 0.15    # Tỉ số mới lệch quá ±15 % tỉ số đang dùng -> nhiều khả năng đo / nhập nhầm, không nhận
RAIL_RATIO_RANGE = (1.0, 2000.0)  # mm / vòng hợp lệ khi nhập tay
ENCODER_POSITIVE = ("ccw", "cw")
# Chưa xác nhận được bằng tài liệu hãng: theo quy ước thường gặp (quy tắc bàn tay phải, trục hướng ra khỏi mặt trục ra)
DEFAULT_ENCODER_POSITIVE = "ccw"
# Hướng dẫn trong mục "_huong_dan" của file khi đổi sang kiểu mới (direction 1 / 0 + encoder_positive)
DIRECTION_HELP = ("direction : chiều trục ra động cơ quay khi khớp quay theo chiều dương của mô hình 3D (giá trị khớp tăng), "
                  "nhìn thẳng vào mặt trục ra (mặt bích quay) của động cơ: 1 = thuận chiều kim đồng hồ, "
                  "0 = ngược chiều kim đồng hồ. Khớp thật quay ngược mô hình 3D thì đổi 1 <-> 0 "
                  "(hoặc bấm ô Chiều quay ở trang Setting -> Hiệu chỉnh).")
ENCODER_HELP = ("encoder_positive : chiều trục ra quay thì góc encoder động cơ RobStride TĂNG, nhìn thẳng vào mặt trục ra: "
                "\"ccw\" (ngược chiều kim đồng hồ) hoặc \"cw\". Kiểm tra 1 lần: Setting -> Hiệu chỉnh -> Đọc encoder "
                "(không cấp lực), xoay tay trục một động cơ theo chiều kim đồng hồ: cột Đang quay phải hiện ↻ thuận KĐH; "
                "nếu không, đổi ô \"Encoder tăng khi trục quay\" ở đó (tự đổi luôn mọi direction 1 <-> 0, robot vẫn chạy "
                "như cũ). Sửa tay giá trị này thì phải đổi luôn mọi direction, nếu không cả 7 khớp sẽ quay ngược.")

class MotorConfigError(ValueError):
    pass

def direction_sign(cw, encoder_positive):
    """Dấu trong công thức đổi góc từ chiều quay khi khớp tăng (1 thuận / 0 ngược chiều kim đồng hồ) và chiều làm
    encoder tăng của động cơ"""
    return (1 if cw else -1) * (1 if encoder_positive == "cw" else -1)

def rotation_sense(encoder_delta_deg, encoder_positive):
    """Chiều trục ra đang quay (nhìn vào mặt trục ra) khi góc encoder đổi một lượng delta: "cw" hoặc "ccw" """
    return "cw" if (encoder_delta_deg > 0) == (encoder_positive == "cw") else "ccw"

class JointMotor:
    def __init__(self, joint, key, cfg, encoder_positive=None):
        """encoder_positive = None: file kiểu cũ, direction (±1) chính là dấu"""
        self.joint, self.key = joint, key                  # "J1", 3
        self.can_id = int(cfg["can_id"])
        self.profile = str(cfg["profile"]).upper()
        raw = int(cfg.get("direction", 1))
        if encoder_positive is None:
            self.encoder_positive, self.sign = DEFAULT_ENCODER_POSITIVE, raw
            self.cw = int((raw > 0) == (self.encoder_positive == "cw"))
        else:
            self.encoder_positive, self.cw = encoder_positive, raw
            self.sign = direction_sign(raw, encoder_positive)
        self.zero_deg = float(cfg.get("zero_deg", 0.0))
        self.prismatic = key == 2
        # Số độ trục ra động cơ ứng với 1 đơn vị khớp (1° hoặc 1 mm)
        if self.prismatic:
            self.scale = 360.0 / float(cfg["mm_per_rev"])
        else:
            self.scale = float(cfg.get("ratio", 1.0))

    @property
    def mm_per_rev(self):
        """Ray GX: số mm ray đi được khi trục ra động cơ quay 1 vòng (None với khớp quay)"""
        return 360.0 / self.scale if self.prismatic else None

    def to_motor_deg(self, joint_value):
        return self.zero_deg + self.sign * self.scale * joint_value

    def to_joint(self, motor_deg):
        return (motor_deg - self.zero_deg) / (self.sign * self.scale)

    def resolve_turns(self, motor_deg, lo, hi, prefer=None):
        """Chọn số vòng động cơ k (góc thật = góc đọc + 360k) để giá trị khớp nằm trong [lo, hi].
        Trả về (k, giá trị khớp, số lựa chọn nếu phải đoán – 0 nếu chắc chắn); không có lựa chọn nào -> None.
          - k = 0 hợp lệ và chỉ có 1 lựa chọn: giữ nguyên (như trước)
          - Nhiều lựa chọn (ray GX dài nhiều vòng động cơ, khớp quay hơn 360°): góc đọc ngoài dải 1 vòng -> số vòng
            còn nguyên, giữ k = 0; ngược lại chọn giá trị gần prefer nhất (vị trí lần trước), không có thì giữ k = 0"""
        base = self.to_joint(motor_deg)
        turn = 360.0 / (self.sign * self.scale)           # Giá trị khớp thay đổi khi động cơ quay 1 vòng
        k_lo, k_hi = sorted(((lo - base) / turn, (hi - base) / turn))
        cands = [(k, base + k * turn) for k in range(math.ceil(k_lo - 1e-9), math.floor(k_hi + 1e-9) + 1)]
        if not cands:
            return None
        if len(cands) == 1:
            return cands[0][0], cands[0][1], 0
        zero = [c for c in cands if c[0] == 0]
        if zero and not SINGLE_TURN_DEG[0] <= motor_deg < SINGLE_TURN_DEG[1]:
            return 0, base, 0
        if prefer is None:
            k, v = zero[0] if zero else min(cands, key=lambda c: abs(c[0]))
        else:
            k, v = min(cands, key=lambda c: abs(c[1] - prefer))
        return k, v, len(cands)

    def motor_speed_rad(self, joint_speed):
        """Tốc độ khớp (°/s hoặc mm/s) -> tốc độ trục ra động cơ (rad/s)"""
        return math.radians(abs(joint_speed * self.scale))

# Giới hạn chuyển động và ngưỡng an toàn khi chạy robot thật (mục "motion" trong config/motor_config.json, có thể bỏ trống)
DEFAULT_MOTION = {
    "max_speed_deg": 90.0,        # Tốc độ lệnh tối đa khớp quay (°/s)
    "max_speed_mm": 150.0,        # Tốc độ lệnh tối đa ray GX (mm/s)
    "max_acc_deg": 360.0,         # Gia tốc lệnh tối đa khớp quay (°/s²) – từ đứng yên tới 90 °/s trong 0,25 s
    "max_acc_mm": 600.0,          # Gia tốc lệnh tối đa ray GX (mm/s²)
    "follow_error_deg": 10.0,     # Lệch bám tối đa khớp quay: |encoder − lệnh| (°)
    "follow_error_mm": 20.0,      # Lệch bám tối đa ray GX (mm)
    "follow_error_time_s": 0.25,  # Lệch quá ngưỡng liên tục lâu hơn -> dừng, khóa
    "temp_warn_c": 60.0,          # Nhiệt độ động cơ: cảnh báo
    "temp_stop_c": 75.0,          # Nhiệt độ động cơ: dừng, khóa
    "torque_warn_ratio": 0.9,     # |mô-men| vượt tỉ lệ này của mô-men tối đa liên tục 0,5 s -> cảnh báo
    # Chống rung (lệnh chỉ gửi 20 lần/giây): hệ số vòng vị trí CSP ghi vào động cơ khi kết nối (mặc định của động
    # cơ ~40 làm động cơ chạy giật theo từng bậc 50 ms); 0 = giữ nguyên giá trị của động cơ
    "loc_kp": 8.0,
    # Đích từ giao diện (nhịp ~20 ms) được nội suy theo thời gian tại (bây giờ − target_delay_s): làm đều nhịp
    # 20 ms / 50 ms mà robot vẫn đi đúng quỹ đạo thời gian của mô phỏng, chỉ trễ cố định chừng này (s)
    "target_delay_s": 0.05,
    # Thả động cơ (kéo tay): % mô-men tối đa của động cơ vẫn giữ lại ở khớp được thả, đặt RIÊNG từng khớp J1..J6
    # ({"J1": %, ..., "J6": %}; file cũ ghi 1 số = mọi khớp như nhau). 0 = thả hoàn toàn (ngắt lực).
    # > 0: khớp vẫn bật lực ở chế độ MIT, giữ được trọng lượng cánh tay; đẩy tay mạnh hơn mức này thì khớp đi theo,
    # buông tay thì đứng lại. Ray GX luôn thả hoàn toàn (quay quá ±720° trục động cơ, ngoài dải khung lệnh MIT).
    # load_motion_limits trả về {khoá khớp: %} (parse_release_hold); giá trị ở đây là mức mặc định của mỗi khớp
    "release_hold_pct": 0.0,
}
RELEASE_HOLD_RANGE = (0.0, 100.0)
RELEASE_HOLD_JOINTS = tuple(k for name, k in JOINT_KEYS.items() if name != "GX")    # J1..J6 (khoá 3..8)

def parse_release_hold(value):
    """Giá trị motion.release_hold_pct trong file -> {khoá khớp: %} của J1..J6 (kẹp trong RELEASE_HOLD_RANGE).
    Kiểu mới {"J1": %, ...}: khớp thiếu / sai -> mặc định; kiểu cũ 1 số: mọi khớp cùng mức đó"""
    lo, hi = RELEASE_HOLD_RANGE
    default = DEFAULT_MOTION["release_hold_pct"]

    def clean(v):
        try:
            v = float(v)
        except (TypeError, ValueError):
            return default
        return min(max(v, lo), hi) if math.isfinite(v) else default
    if isinstance(value, dict):
        names = {k: name for name, k in JOINT_KEYS.items()}
        return {k: clean(value.get(names[k], default)) for k in RELEASE_HOLD_JOINTS}
    return {k: clean(default if value is None else value) for k in RELEASE_HOLD_JOINTS}

def save_release_hold(values, path=None):
    """Ghi lực giữ khi thả của các khớp trong values ({khoá khớp: %}); khớp khác giữ mức đang có trong file.
    Luôn ghi đủ J1..J6 dạng {"J1": %, ...} (file cũ 1 số được đổi sang kiểu từng khớp, giữ nguyên mức cũ)"""
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    motion = data.setdefault("motion", {})
    current = parse_release_hold(motion.get("release_hold_pct"))
    lo, hi = RELEASE_HOLD_RANGE
    for k, v in values.items():
        if k in current:
            current[k] = min(max(float(v), lo), hi)
    names = {k: name for name, k in JOINT_KEYS.items()}
    motion["release_hold_pct"] = {names[k]: round(current[k], 3) for k in RELEASE_HOLD_JOINTS}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

# Chế độ điều khiển động cơ khi chạy robot thật (mục "motion"), chọn ở trang Setting.
#   csp: vị trí đồng bộ chu kỳ (run_mode 5) – phần mềm gửi vị trí 20 lần/giây, vòng vị trí của động cơ bám liên tục
#   pp : vị trí theo hồ sơ (run_mode 1) – động cơ tự tạo hồ sơ tăng / giảm tốc tới vị trí đặt (vel_max, acc_set)
#   mit: điều khiển trở kháng (run_mode 0) – mô-men = kp·(vị trí đặt − vị trí) + kd·(vận tốc đặt − vận tốc)
# Chế độ vận tốc (2) và dòng / mô-men (3) không dùng cho tay máy: không tự giữ vị trí khi mất lệnh
CONTROL_MODES = ("csp", "pp", "mit")
CONTROL_MODE_TEXT = {"csp": "settings.motor_mode_csp", "pp": "settings.motor_mode_pp",
                     "mit": "settings.motor_mode_mit"}           # Khoá chữ hiển thị (trang Setting, nhật ký)
CONTROL_MODE_HINT = {"csp": "settings.motor_mode_hint_csp", "pp": "settings.motor_mode_hint_pp",
                     "mit": "settings.motor_mode_hint_mit"}
DEFAULT_CONTROL = ("csp", 80.0, 2.0)
MIT_KP_RANGE = (1.0, 500.0)      # Nm/rad – khung lệnh MIT mã hoá kp trong 0 … 500
MIT_KD_RANGE = (0.0, 5.0)        # Nm·s/rad – khung lệnh MIT mã hoá kd trong 0 … 5
MIT_GAIN_JOINTS = tuple(JOINT_KEYS.values())

def _clean_gain(value, fallback, bounds):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return fallback
    return min(max(value, bounds[0]), bounds[1]) if math.isfinite(value) else fallback

def load_mit_gains(path=None):
    """Trả về {khóa khớp: (kp, kd)}; cấu hình cũ scalar được mở rộng thành 7 cặp giống nhau."""
    _, default_kp, default_kd = DEFAULT_CONTROL
    section = {}
    try:
        with open(path or resource_path(CONFIG_FILE), encoding="utf-8") as f:
            section = json.load(f).get("motion", {})
            if not isinstance(section, dict):
                section = {}
    except (OSError, ValueError, AttributeError):
        pass
    base_kp = _clean_gain(section.get("mit_kp"), default_kp, MIT_KP_RANGE)
    base_kd = _clean_gain(section.get("mit_kd"), default_kd, MIT_KD_RANGE)
    kp_map = section.get("mit_kp_by_joint", {})
    kd_map = section.get("mit_kd_by_joint", {})
    if not isinstance(kp_map, dict):
        kp_map = {}
    if not isinstance(kd_map, dict):
        kd_map = {}
    key_names = {key: name for name, key in JOINT_KEYS.items()}
    return {key: (_clean_gain(kp_map.get(key_names[key]), base_kp, MIT_KP_RANGE),
                  _clean_gain(kd_map.get(key_names[key]), base_kd, MIT_KD_RANGE))
            for key in MIT_GAIN_JOINTS}

def load_control_mode(path=None):
    """(chế độ, Kp trung bình, Kd trung bình) – bộ ba giữ tương thích với phần nhật ký cũ."""
    mode, kp, kd = DEFAULT_CONTROL
    section = {}
    try:
        with open(path or resource_path(CONFIG_FILE), encoding="utf-8") as f:
            section = json.load(f).get("motion", {})
            if not isinstance(section, dict):
                section = {}
    except (OSError, ValueError, AttributeError):
        pass
    value = str(section.get("control_mode", mode)).lower()
    mode = value if value in CONTROL_MODES else mode
    gains = load_mit_gains(path)
    kp = sum(pair[0] for pair in gains.values()) / len(gains)
    kd = sum(pair[1] for pair in gains.values()) / len(gains)
    return mode, kp, kd

def save_control_mode(mode, kp, kd, path=None):
    """Ghi chế độ + Kp/Kd; kp, kd nhận dict theo khóa khớp hoặc scalar để nâng cấp file cấu hình cũ."""
    if mode not in CONTROL_MODES:
        raise ValueError(f"control_mode phải là {', '.join(CONTROL_MODES)}")
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    motion = data.setdefault("motion", {})
    motion["control_mode"] = mode
    key_names = {key: name for name, key in JOINT_KEYS.items()}
    old_gains = load_mit_gains(path)
    gains = {}
    for key in MIT_GAIN_JOINTS:
        old_kp, old_kd = old_gains[key]
        kp_value = kp.get(key, old_kp) if isinstance(kp, dict) else kp
        kd_value = kd.get(key, old_kd) if isinstance(kd, dict) else kd
        gains[key] = (_clean_gain(kp_value, old_kp, MIT_KP_RANGE),
                      _clean_gain(kd_value, old_kd, MIT_KD_RANGE))
    motion["mit_kp_by_joint"] = {key_names[k]: round(v[0], 3) for k, v in gains.items()}
    motion["mit_kd_by_joint"] = {key_names[k]: round(v[1], 3) for k, v in gains.items()}
    # Giữ các trường scalar để cấu hình vẫn có fallback rõ ràng cho bản app cũ.
    motion["mit_kp"] = round(sum(v[0] for v in gains.values()) / len(gains), 3)
    motion["mit_kd"] = round(sum(v[1] for v in gains.values()) / len(gains), 3)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

def load_motion_limits(path=None):
    """Đọc mục "motion" của config/motor_config.json; thiếu / sai giá trị -> dùng giá trị mặc định"""
    out = dict(DEFAULT_MOTION, release_hold_pct=parse_release_hold(None))
    try:
        with open(path or resource_path(CONFIG_FILE), encoding="utf-8") as f:
            section = json.load(f).get("motion", {})
    except (OSError, ValueError, AttributeError):
        return out
    if not isinstance(section, dict):
        return out
    for key, default in DEFAULT_MOTION.items():
        if key == "release_hold_pct":
            continue
        try:
            value = float(section.get(key, default))
        except (TypeError, ValueError):
            continue
        if math.isfinite(value) and (value > 0 or (value == 0 and key in ("loc_kp", "target_delay_s"))):
            out[key] = value
    out["release_hold_pct"] = parse_release_hold(section.get("release_hold_pct"))      # {khoá khớp: %} J1..J6
    return out

def save_motion_value(key, value, path=None):
    """Ghi 1 giá trị của mục "motion" (giữ nguyên các trường khác của file)"""
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    data.setdefault("motion", {})[key] = round(float(value), 3)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

def upgrade_joint_names(joints):
    """File kiểu cũ (J1 = ray, J2..J7 = khớp quay) -> tên mới (GX, J1..J6)"""
    if "GX" in joints or "J7" not in joints:
        return joints
    return {("GX" if k == "J1" else f"J{int(k[1:]) - 1}") if re.fullmatch(r"J[1-7]", k) else k: v
            for k, v in joints.items()}

def load_motor_config(limits=None, path=None):
    """Đọc và kiểm tra config/motor_config.json; trả về (baudrate, {khoá khớp: JointMotor}). Sai -> MotorConfigError"""
    try:
        with open(path or resource_path(CONFIG_FILE), encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError) as ex:
        raise MotorConfigError(f"{CONFIG_FILE}: {ex}")
    joints = upgrade_joint_names(data.get("joints", {}))
    # Kiểu mới có encoder_positive: direction = 1 (thuận) / 0 (ngược chiều kim đồng hồ); kiểu cũ: direction = ±1
    encoder_positive = data.get("encoder_positive")
    if encoder_positive is not None:
        encoder_positive = str(encoder_positive).strip().lower()
        if encoder_positive not in ENCODER_POSITIVE:
            raise MotorConfigError(f"{CONFIG_FILE}: encoder_positive phải là \"ccw\" hoặc \"cw\"")
    motors = {}
    for name, key in JOINT_KEYS.items():
        if name not in joints:
            raise MotorConfigError(f"{CONFIG_FILE}: thiếu khớp {name}")
        cfg = joints[name]
        raw = cfg.get("direction", 1) if isinstance(cfg, dict) else None
        if encoder_positive is not None and raw not in (0, 1):
            raise MotorConfigError(f"{CONFIG_FILE}: {name} direction phải là 1 (thuận chiều kim đồng hồ) "
                                   f"hoặc 0 (ngược chiều kim đồng hồ)")
        if encoder_positive is None and raw not in (1, -1):
            raise MotorConfigError(f"{CONFIG_FILE}: {name} direction phải là 1 hoặc -1 (file kiểu cũ, chưa có "
                                   f"encoder_positive)")
        try:
            m = JointMotor(name, key, cfg, encoder_positive)
        except (KeyError, TypeError, ValueError, ZeroDivisionError) as ex:
            raise MotorConfigError(f"{CONFIG_FILE}: {name} sai định dạng ({ex})")
        if not 1 <= m.can_id <= 127:
            raise MotorConfigError(f"{CONFIG_FILE}: {name} can_id phải trong 1..127")
        if m.profile not in PROFILES:
            raise MotorConfigError(f"{CONFIG_FILE}: {name} profile phải là RS00 hoặc EL05")
        if not m.scale > 0:
            raise MotorConfigError(f"{CONFIG_FILE}: {name} ratio / mm_per_rev phải lớn hơn 0")
        motors[key] = m
    ids = [m.can_id for m in motors.values()]
    duplicated = sorted({i for i in ids if ids.count(i) > 1})
    if duplicated:
        raise MotorConfigError(f"{CONFIG_FILE}: trùng can_id {duplicated} – mỗi động cơ phải có 1 ID riêng")
    return int(data.get("baudrate", 921600)), motors

def save_zero_offsets(zero_by_joint, path=None):
    """Ghi zero_deg mới cho các khớp (giữ nguyên các trường khác của file)"""
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    data["joints"] = upgrade_joint_names(data.get("joints", {}))
    for name, key in JOINT_KEYS.items():
        if key in zero_by_joint:
            data["joints"][name]["zero_deg"] = round(float(zero_by_joint[key]), 4)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

def to_direction_format(data):
    """File kiểu cũ (direction = ±1, chưa có encoder_positive) -> kiểu mới (direction 1 / 0 + encoder_positive), giữ
    nguyên chiều quay thực tế của mọi khớp (dấu trong công thức đổi không đổi) và cập nhật hướng dẫn trong file.
    File đã ở kiểu mới: trả về nguyên như cũ"""
    if "encoder_positive" in data:
        return data
    enc = DEFAULT_ENCODER_POSITIVE
    joints = upgrade_joint_names(data.get("joints", {}))
    for cfg in joints.values():
        if isinstance(cfg, dict) and cfg.get("direction", 1) in (1, -1):
            cfg["direction"] = int((int(cfg.get("direction", 1)) > 0) == (enc == "cw"))
    help_lines = data.get("_huong_dan")
    if isinstance(help_lines, list):
        new_help = []
        for line in help_lines:
            if isinstance(line, str) and line.lstrip().startswith("direction"):
                new_help += [DIRECTION_HELP, ENCODER_HELP]
            else:
                new_help.append(line)
        if ENCODER_HELP not in new_help:
            new_help += [DIRECTION_HELP, ENCODER_HELP]
        help_lines = new_help
    out = {}
    for k, v in data.items():
        if k == "joints":
            if "encoder_positive" not in out:
                out["encoder_positive"] = enc
            out[k] = joints
        else:
            out[k] = help_lines if k == "_huong_dan" else v
        if k == "baudrate":
            out["encoder_positive"] = enc               # Ngay sau baudrate cho dễ thấy
    out.setdefault("encoder_positive", enc)
    out.setdefault("joints", joints)
    return out

def save_direction(key, cw, path=None):
    """Ghi chiều quay của 1 khớp (1 = thuận, 0 = ngược chiều kim đồng hồ khi khớp tăng); file kiểu cũ được đổi sang
    kiểu mới trước (giữ nguyên chiều quay của các khớp khác)"""
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = to_direction_format(json.load(f))
    name = next(n for n, k in JOINT_KEYS.items() if k == key)
    data["joints"][name]["direction"] = 1 if cw else 0
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

def save_encoder_positive(value, path=None):
    """Đổi encoder_positive ("ccw" / "cw") và đổi luôn direction của mọi khớp (1 <-> 0): dấu trong công thức đổi giữ
    nguyên nên robot chạy y như cũ, chỉ nhãn thuận / ngược chiều kim đồng hồ đúng lại. Trả về True nếu có đổi"""
    value = str(value).strip().lower()
    if value not in ENCODER_POSITIVE:
        raise ValueError("encoder_positive phải là \"ccw\" hoặc \"cw\"")
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = to_direction_format(json.load(f))
    if str(data.get("encoder_positive")).lower() == value:
        return False
    data["encoder_positive"] = value
    for cfg in data["joints"].values():
        if isinstance(cfg, dict) and cfg.get("direction", 1) in (0, 1):
            cfg["direction"] = 0 if cfg.get("direction", 1) else 1
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")
    return True

def rail_ratio_from_measure(mm_per_rev, shown_mm, measured_mm):
    """Tỉ số truyền ray đúng từ một lần đo: phần mềm tính ray đã đi shown_mm theo tỉ số mm_per_rev đang dùng, tức trục
    động cơ đã quay shown_mm / mm_per_rev vòng; thước đo được measured_mm -> mm / vòng = measured_mm / số vòng đó"""
    return mm_per_rev * measured_mm / shown_mm

def save_rail_ratio(mm_per_rev, path=None):
    """Ghi mm_per_rev mới của ray GX (giữ nguyên các trường khác của file)"""
    path = path or resource_path(CONFIG_FILE)
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    data["joints"] = upgrade_joint_names(data.get("joints", {}))
    data["joints"]["GX"]["mm_per_rev"] = round(float(mm_per_rev), 4)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

def type2_feedback_ok(motor, limits):
    """Khung Type 2 chỉ mã hoá ±720° ở trục ra động cơ: khớp nào cần quay quá dải này phải đọc thanh ghi 0x7019.
    Khung lệnh MIT dùng cùng dải ±720° nên chỉ khớp thoả điều kiện này mới chạy được chế độ MIT"""
    lo, hi = limits
    return all(abs(motor.to_motor_deg(v)) <= TYPE2_RANGE_DEG for v in (lo, hi))
