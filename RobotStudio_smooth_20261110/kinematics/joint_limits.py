from PyQt5.QtCore import QObject, pyqtSignal
from kinematics.robot_model import load_robot_config
from core.user_settings import load_rail_limits, save_rail_limits, load_rail_physical, load_rail_ik, save_rail_ik

# ==========================================
# GIỚI HẠN KHỚP DÙNG CHUNG CHO TOÀN PHẦN MỀM
#   - Giới hạn vật lý của mọi khớp đọc từ config/robot_config.xml
#   - Trục ngoài (ray GX): người dùng được thu hẹp hành trình ở trang Setting (lưu QSettings),
#     không được vượt hành trình vật lý. Đổi hành trình ray trong robot_config.xml: giới hạn đã đặt bị kẹp vào hành
#     trình mới; nếu trước đó người dùng để hết hành trình thì giới hạn theo luôn hành trình mới
#   - Đổi giới hạn -> phát tín hiệu changed: thanh trượt, động học ngược, điểm Home, chương trình
#     và lệnh gửi xuống robot thật đều dùng giới hạn mới ngay
#   - Tuỳ chọn ray khi giải động học ngược (tự do / ưu tiên tay máy / khoá ray, quãng tối đa mỗi lần giải)
#     -> tín hiệu rail_ik_changed, chỉ bộ giải động học dùng
# ==========================================

RAIL = 2                 # Khoá khớp GX (ray)
MIN_RAIL_SPAN = 10.0     # Hành trình ray tối thiểu được phép đặt (mm)
RAIL_IK_MODES = ("free", "arm_first", "locked")     # Trùng RAIL_MODES trong control_robot.py

class JointLimits(QObject):
    changed = pyqtSignal()
    rail_ik_changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.physical = dict(load_robot_config()[3])
        plo, phi = self.physical[RAIL]
        lo, hi = load_rail_limits(plo, phi)
        old = load_rail_physical()
        if old is not None and old != (plo, phi) and abs(lo - old[0]) < 1e-9 and abs(hi - old[1]) < 1e-9:
            lo, hi = plo, phi           # Lần trước để hết hành trình -> theo hành trình mới trong robot_config.xml
        lo, hi = max(lo, plo), min(hi, phi)
        self.rail = self.validate_rail(lo, hi) or self.physical[RAIL]
        mode, travel = load_rail_ik()
        self.rail_mode = mode if mode in RAIL_IK_MODES else "free"
        self.rail_max_travel = max(0.0, travel)

    def set_rail_ik(self, mode, max_travel):
        """Đổi cách ray tham gia khi giải động học ngược (lưu lại cho lần mở sau)"""
        mode = mode if mode in RAIL_IK_MODES else "free"
        max_travel = max(0.0, float(max_travel))
        if (mode, max_travel) != (self.rail_mode, self.rail_max_travel):
            self.rail_mode, self.rail_max_travel = mode, max_travel
            save_rail_ik(mode, max_travel)
            self.rail_ik_changed.emit()

    def validate_rail(self, lo, hi):
        """Giới hạn ray hợp lệ (nằm trong hành trình vật lý, dài ít nhất MIN_RAIL_SPAN) hoặc None"""
        plo, phi = self.physical[RAIL]
        if lo < plo - 1e-9 or hi > phi + 1e-9 or hi - lo < MIN_RAIL_SPAN - 1e-9:
            return None
        return float(lo), float(hi)

    def limits(self):
        """{khớp: (min, max)} đang áp dụng (ray GX theo cài đặt của người dùng)"""
        out = dict(self.physical)
        out[RAIL] = self.rail
        return out

    def set_rail(self, lo, hi):
        """Đặt giới hạn ray; trả về False nếu không hợp lệ (giữ giới hạn cũ)"""
        valid = self.validate_rail(lo, hi)
        if valid is None:
            return False
        if valid != self.rail:
            self.rail = valid
            save_rail_limits(*valid, self.physical[RAIL])
            self.changed.emit()
        return True

    def clamp(self, q):
        """Kẹp tư thế {khớp: giá trị} vào giới hạn đang áp dụng"""
        lim = self.limits()
        return {i: min(max(v, lim[i][0]), lim[i][1]) for i, v in q.items()}

_limits = None

def joint_limits():
    global _limits
    if _limits is None:
        _limits = JointLimits()
    return _limits
