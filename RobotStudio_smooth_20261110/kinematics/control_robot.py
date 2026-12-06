import hashlib
import math
import os
import shutil
from functools import lru_cache
import numpy as np
from kinematics.robot_model import (load_robot_config, load_dh_table, dh_table_path, x_rotation_matrix,
                                    y_rotation_matrix, z_rotation_matrix)

# ==========================================
# ĐỘNG HỌC THUẬN / NGƯỢC 7 TRỤC ĐỒNG BỘ
#   GX (khâu 2): tịnh tiến trên ray (mm)
#   J1..J6 (khâu 3..8): khớp quay (°)
# Robot có 7 bậc tự do > 6 bậc của tư thế TCP -> dư 1 bậc (redundant).
# Động học thuận theo Denavit–Hartenberg chuẩn: T_TCP = T_base·A1(GX)·A2(J1)…A7(J6)·T_tool,
#   A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i). Bảng DH đọc từ config/dh_table.xml, lập từ gốc khớp + trục khớp trong
#   config/robot_config.xml (dh_from_cad). File ghi dấu (source_hash) của robot_config.xml đã dùng để lập bảng:
#   lúc mở phần mềm, sync_dh_table() tự lập lại file khi robot_config.xml đã đổi (hoặc chưa có file / file lỗi).
#   robot_config.xml vẫn dùng để đặt file STL lên khung 3D và kiểm tra bảng DH có khớp mô hình CAD không.
# Giải đồng thời cả 7 khớp bằng Damped Least Squares (Jacobian giả nghịch đảo có giảm chấn thích nghi):
#   Δx = J_wᵀ(J_w·J_wᵀ + λ²I)⁻¹·e_w, J_w = W·J, e_w = W·e, W = diag(1, 1, 1, w_O, w_O, w_O)
#   -> 3 hàng hướng của Jacobian và sai số hướng cùng nhân w_O, mọi hàng cùng đơn vị mm.
#
# Tối ưu tốc độ:
#   - Bảng DH và các ma trận hằng tính sẵn 1 lần; 7 ma trận A_i tính cùng lúc (véc-tơ hoá);
#     FK và Jacobian chung 1 lần duyệt.
#   - Một lần SVD mỗi vòng lặp cho cả σ_min, bước DLS và phép chiếu không gian null.
#   - Biến nội bộ chuẩn hoá: khớp quay theo rad, GX theo (mm / PRISMATIC_SCALE) để 7 khớp cùng thang đo,
#     tránh việc bộ giải ưu tiên sai khớp (1 mm ray "rẻ" ngang 1 rad xoay).
#   - Giảm chấn tăng dần khi gần điểm kỳ dị -> robot chậm lại êm thay vì nhảy góc.
#   - Lần giải không còn tiến triển (kẹt ở cực tiểu cục bộ / giới hạn khớp) dừng sớm để thử điểm xuất phát khác.
# Trục ngoài (ray GX) khi giải: tự do / ưu tiên tay máy / khoá ray, kèm quãng ray tối đa mỗi lần giải.
# ==========================================

JOINT_IDS = list(range(2, 9))          # Khóa khớp giống MovePage.joint_values
N_JOINTS = len(JOINT_IDS)
M_TCP_OFFSET = x_rotation_matrix(90)   # Hệ TCP so với mặt bích cuối (xoay 90° quanh X)
R_TCP_OFFSET = M_TCP_OFFSET[:3, :3]
AXIS_INDEX = {'x': 0, 'y': 1, 'z': 2}

PRISMATIC_SCALE = 300.0   # 1 đơn vị nội bộ của GX = 300 mm (cỡ tầm với tay máy)
ORI_WEIGHT = 200.0        # Trọng số hướng w_O (mm/rad): nhân vào sai số hướng và 3 hàng hướng của Jacobian
# Giảm chấn thích nghi (λ_min, λ_max, ε), đơn vị mm: λ² = λ_min² + (1 - (σ_min/ε)²)·λ_max² khi σ_min < ε
IK_DAMPING = (0.5, 15.0, 10.0)    # Giải toàn cục (inverse): chỉ cần chống kỳ dị cho vòng lặp, hội tụ chính xác
# Bám thời gian thực (jog_step): bước DLS lớn nhất theo một hướng kỳ dị là |e|/(2λ); bước nhiệm vụ 2 mm mỗi chu kỳ
# 20 ms (100 mm/s) với ngân sách 2° = 0,035 rad mỗi chu kỳ cho khớp cần λ_max ≥ 2 / (2·0,035) ≈ 29 mm -> robot chậm
# lại êm ở gần kỳ dị thay vì bị cắt bước (đổi hướng, rung); ε ≈ 2·λ_max: σ_min mà tốc độ khớp bắt đầu bị giới hạn.
JOG_DAMPING = (0.5, 30.0, 60.0)
STALL_ITERS = 20          # Sai số không giảm thêm 0,1 % sau chừng này vòng -> dừng lần giải, thử điểm xuất phát khác

# Tuỳ chọn trục ngoài (ray GX) khi giải động học ngược (chọn ở trang Setting)
RAIL_FREE = "free"            # Ray và tay máy cùng giải (mặc định)
RAIL_ARM_FIRST = "arm_first"  # Ưu tiên tay máy: thử giữ ray đứng yên, chỉ chạy ray khi tay máy không tự với tới
RAIL_LOCKED = "locked"        # Khoá ray: giữ nguyên vị trí ray, chỉ giải 6 khớp quay
RAIL_MODES = (RAIL_FREE, RAIL_ARM_FIRST, RAIL_LOCKED)
RAIL_WEIGHT = 10.0            # Ưu tiên tay máy khi bám thời gian thực: 1 bước ray "đắt" gấp 10 lần

# Bảng DH trong config/dh_table.xml lệch mô hình CAD quá ngưỡng này -> cảnh báo khi khởi động
DH_TOL_MM = 0.01
DH_TOL_DEG = 0.01
DH_JOINT_NAMES = ["GX", "J1", "J2", "J3", "J4", "J5", "J6"]
DH_BACKUP_SUFFIX = ".bak"     # Bảng cũ được chép sang config/dh_table.xml.bak trước khi phần mềm lập lại
DH_HEADER = """<?xml version="1.0" encoding="UTF-8"?>
<!--
  BẢNG DENAVIT–HARTENBERG CHUẨN – robot 7 trục (ray GX + 6 khớp quay J1 … J6)
  Phần mềm tính động học thuận theo bảng này:
      T_TCP = T_base · A_1(GX) · A_2(J1) · … · A_7(J6) · T_tool
      A_i   = Rz(theta_i) · Tz(d_i) · Tx(a_i) · Rx(alpha_i)
  Khớp quay (revolute):      theta_i = q_i + theta   (theta là góc lệch gốc); d, a, alpha là hằng số
  Khớp tịnh tiến (prismatic): d_i = q_GX + d        (d là độ lệch gốc); theta, a, alpha là hằng số
  q_i: giá trị khớp hiển thị trên phần mềm. Đơn vị: mm và độ.
  Base: hệ DH 0 so với hệ gốc; Tool: hệ TCP so với hệ DH cuối; x y z (mm), rx ry rz (°, thứ tự Rz·Ry·Rx).
  id trùng id khâu trong robot_config.xml; name, link, type chỉ để đọc.
  Lập tự động từ config/robot_config.xml. source_hash là dấu của robot_config.xml đã dùng: sửa robot_config.xml
  (gốc khâu, trục khớp, tên khâu) thì lần mở phần mềm sau tự lập lại file này (bảng cũ chép sang dh_table.xml.bak).
  Sửa tay bảng này thì giữ nguyên source_hash để phần mềm không ghi đè.
-->
"""

def robot_config_hash(t, axes, link_names):
    """Dấu của phần hình học trong robot_config.xml (gốc khâu, trục khớp, tên khâu – không gồm giới hạn khớp)"""
    parts = [f"{i}:{link_names.get(i, '')}:{axes.get(i, 'z')}:" +
             (",".join(f"{float(v):.6f}" for v in t[i]) if i in t else "") for i in range(1, 9)]
    return hashlib.sha1(";".join(parts).encode("utf-8")).hexdigest()[:16]

def _num(v):
    s = f"{v:.6f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s

def _rpy(R):
    rx, ry, rz = matrix_to_rpy(R)
    if abs(abs(rx) - 180) < 1e-9 and abs(abs(rz) - 180) < 1e-9:   # Rz(180)·Ry(β)·Rx(180) = Ry(180 − β): ghi gọn hơn
        rx, ry, rz = 0.0, (180 - ry + 180) % 360 - 180, 0.0
        ry = 180.0 if abs(ry + 180) < 1e-9 else ry
    return rx, ry, rz

def dh_pose_attrs(T):
    """Thuộc tính x y z rx ry rz của <Base> / <Tool> từ ma trận 4x4"""
    vals = list(T[:3, 3]) + list(_rpy(T[:3, :3]))
    return " ".join(f'{k}="{_num(v)}"' for k, v in zip(("x", "y", "z", "rx", "ry", "rz"), vals))

def dh_table_xml(table, T_base, T_tool, link_names, source_hash):
    """Nội dung config/dh_table.xml cho bảng [(θ0 rad, d0, a, α rad)] của 7 khớp"""
    lines = [DH_HEADER + f'<DHTable convention="standard" length_unit="mm" angle_unit="deg" source_hash="{source_hash}">',
             f"    <Base {dh_pose_attrs(T_base)} />"]
    for k, (i, (th, d, a, al)) in enumerate(zip(JOINT_IDS, table)):
        kind = "prismatic" if k == 0 else "revolute"
        lines.append(f'    <Joint id="{i}" name="{DH_JOINT_NAMES[k]}" link="{link_names.get(i, "")}" type="{kind}" '
                     f'theta="{_num(math.degrees(th))}" d="{_num(d)}" a="{_num(a)}" alpha="{_num(math.degrees(al))}" />')
    lines.append(f"    <Tool {dh_pose_attrs(T_tool)} />")
    lines.append("</DHTable>\n")
    return "\n".join(lines)

# ==========================================
# BẢNG DENAVIT–HARTENBERG
# ==========================================
def dh_matrix(theta, d, a, alpha):
    """Ma trận DH chuẩn A = Rz(θ)·Tz(d)·Tx(a)·Rx(α) (θ, α: rad; d, a: mm)"""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])

def _frame(x, z, o):
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, o
    return T

def _signed_angle(u, v, axis):
    """Góc quay từ u tới v quanh axis (rad)"""
    return math.atan2(float(np.cross(u, v) @ axis), float(u @ v))

def dh_from_cad(origins, dirs):
    """
    Lập bảng DH chuẩn từ dữ liệu CAD (gốc khớp + phương trục khớp ở tư thế 0, trong hệ gốc):
      hệ F(i-1) có z nằm trên trục khớp i; x(i) là đường vuông góc chung của z(i-1) và z(i), hướng từ z(i-1) sang z(i);
      hai trục song song -> đường vuông góc chung không duy nhất, chọn chân tại gốc F(i-1) (d_i = 0);
      hai trục cắt nhau -> x(i) = z(i-1) × z(i); hệ cuối F7 đặt tại gốc khâu cuối (TCP), z7 = trục J6.
    Trả về (bảng [(θ0, d0, a, α)] của 7 khớp, [F0 … F7] 4x4 ở tư thế 0)
    """
    n = len(origins)
    lines = [(origins[k], dirs[k]) for k in range(n)] + [(origins[-1], dirs[-1])]
    z0 = dirs[0]
    x0 = np.eye(3)[int(np.argmin(np.abs(z0)))]           # Trục gốc ít trùng z0 nhất, trực giao hoá
    x0 = x0 - (x0 @ z0) * z0
    O, X, Z = [origins[0]], [x0 / np.linalg.norm(x0)], [z0]
    table = []
    for j in range(1, n + 1):
        p0, zp = O[-1], Z[-1]
        p1, z1 = lines[j]
        c = np.cross(zp, z1)
        if np.linalg.norm(c) < 1e-9:                     # Song song hoặc trùng
            w = (p1 - p0) - ((p1 - p0) @ z1) * z1
            if j == n or np.linalg.norm(w) < 1e-9:       # Trùng trục: giữ x, gốc tại điểm khai báo trên trục
                x, H, Oj = X[-1], p0 + ((p1 - p0) @ zp) * zp, p1
            else:
                x, H, Oj = w / np.linalg.norm(w), p0, p0 + w
        else:                                            # Chéo nhau / cắt nhau: chân đường vuông góc chung
            A = np.array([[zp @ zp, -(zp @ z1)], [zp @ z1, -(z1 @ z1)]])
            s, t = np.linalg.solve(A, [(p1 - p0) @ zp, (p1 - p0) @ z1])
            H, Oj = p0 + s * zp, p1 + t * z1
            w = Oj - H
            x = w / np.linalg.norm(w) if np.linalg.norm(w) > 1e-9 else c / np.linalg.norm(c)
        table.append((_signed_angle(X[-1], x, zp), float((H - p0) @ zp), float((Oj - H) @ x), _signed_angle(zp, z1, x)))
        O.append(Oj); X.append(x); Z.append(z1)
    return table, [_frame(x, z, o) for x, z, o in zip(X, Z, O)]

def pose_matrix(x, y, z, rx, ry, rz):
    """Vị trí (mm) + hướng RX, RY, RZ (°, thứ tự Rz·Ry·Rx) -> ma trận 4x4"""
    T = np.eye(4); T[:3, :3] = rpy_to_matrix(rx, ry, rz); T[:3, 3] = (x, y, z)
    return T

def cad_model(t, axes):
    """Mô hình CAD ở tư thế 0 (mọi hệ khâu song song hệ gốc): gốc khớp k = tổng các độ dời t, phương trục khớp,
    tư thế TCP (gốc khâu cuối, xoay R_TCP_OFFSET)"""
    origins = np.cumsum(np.array([t[i] for i in JOINT_IDS], dtype=float), axis=0)
    dirs = [np.eye(3)[AXIS_INDEX[axes.get(i, 'z')]] for i in JOINT_IDS]
    tcp0 = np.eye(4); tcp0[:3, :3] = R_TCP_OFFSET; tcp0[:3, 3] = origins[-1]
    return origins, dirs, tcp0

def cad_dh_table(t, axes):
    """Bảng DH lập từ mô hình CAD -> (bảng [(θ0 rad, d0, a, α rad)], T_base, T_tool)"""
    origins, dirs, tcp0 = cad_model(t, axes)
    table, F = dh_from_cad(origins, dirs)
    return table, F[0], np.linalg.inv(F[-1]) @ tcp0

class RobotKinematics:
    def __init__(self):
        t, axes, link_names, limits = load_robot_config()
        self.axes = {i: axes.get(i, 'z') for i in JOINT_IDS}
        self.limits = {i: limits[i] for i in JOINT_IDS}
        self._t = [np.array(t[i], dtype=float) for i in JOINT_IDS]
        self._ax = [AXIS_INDEX[self.axes[i]] for i in JOINT_IDS]
        self.config_hash = robot_config_hash(t, axes, link_names)
        # Bảng DH: đọc config/dh_table.xml. Chưa có file / đọc lỗi / bảng cũ (robot_config.xml đã đổi sau khi lập bảng:
        # dấu source_hash khác và bảng lệch mô hình CAD) -> dùng bảng lập từ robot_config.xml (sync_dh_table ghi ra file).
        # Dấu trùng mà bảng vẫn lệch CAD là bảng sửa tay -> giữ, khi khởi động phần mềm cảnh báo
        self.dh_source, self.dh_error, self.dh_stale, self.dh_file_mismatch = "cad", None, False, None
        try:
            table = load_dh_table()
        except ValueError as e:
            table, self.dh_error = None, str(e)
        if table:
            self._use_table([(math.radians(th), d, a, math.radians(al))
                             for th, d, a, al in (table["joints"][i] for i in JOINT_IDS)],
                            pose_matrix(*table["base"]), pose_matrix(*table["tool"]), t)
            self.dh_source, self.dh_file_mismatch = "file", self.dh_mismatch
            self.dh_stale = not self.dh_matches_cad and table.get("source_hash") != self.config_hash
        if self.dh_source != "file" or self.dh_stale:
            self._use_table(*cad_dh_table(t, self.axes), t)
            self.dh_source = "cad"
        self.rail_mode, self.rail_max_travel = RAIL_FREE, 0.0
        self.set_limits(self.limits)

    def _use_table(self, dh, T_base, T_tool, t):
        """Dùng bảng DH [(θ0 rad, d0, a, α rad)] + T_base, T_tool: tính sẵn các hằng số, độ lệch so với CAD, tầm với"""
        self.dh, self.T_base, self.T_tool = dh, T_base, T_tool
        # Hệ DH F0 … F7 ở tư thế 0
        x0 = np.zeros(N_JOINTS)
        F = [self.T_base]
        for k in range(N_JOINTS):
            F.append(F[-1] @ self.dh_link(k, x0))
        # Hằng số để đặt file STL theo hệ khâu CAD và lấy gốc khớp theo CAD khi tính bằng DH:
        #   hệ khâu k (CAD) = F(k+1)·_link_fix[k];  gốc khớp k = F(k)·_joint_pt[k] (chiếu lên trục khớp DH)
        origins, dirs, tcp0 = cad_model(t, self.axes)
        self._link_fix, self._joint_pt = [], []
        for k in range(N_JOINTS):
            M0 = np.eye(4); M0[:3, 3] = origins[k]
            self._link_fix.append(np.linalg.inv(F[k + 1]) @ M0)
            self._joint_pt.append(np.array([0.0, 0.0, (np.linalg.inv(F[k]) @ np.append(origins[k], 1.0))[2]]))
        self._prepare_links()
        self.dh_mismatch = self._cad_mismatch(F, origins, dirs, tcp0)
        # Tầm với: TCP luôn cách gốc trục J1 không quá tổng khoảng cách gốc khớp J1 -> J2 -> … -> J6 -> TCP
        pts = [F[k][:3, :3] @ self._joint_pt[k] + F[k][:3, 3] for k in range(1, N_JOINTS)]
        pts.append((F[-1] @ self.T_tool)[:3, 3])
        self._reach = float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))

    def _cad_mismatch(self, F, origins, dirs, tcp0):
        """Độ lệch lớn nhất giữa bảng DH đang dùng và mô hình CAD ở tư thế 0: (mm, °).
        Trục khớp (phương + vị trí) và tư thế TCP ở tư thế 0 trùng nhau thì hai mô hình cho cùng động học thuận"""
        mm = deg = 0.0
        for k in range(N_JOINTS):
            z, o = F[k][:3, 2], F[k][:3, 3]
            deg = max(deg, math.degrees(math.acos(min(1.0, max(-1.0, float(z @ dirs[k]))))))
            if k > 0:                                    # Khớp tịnh tiến: chỉ phương trục có ý nghĩa
                w = origins[k] - o
                mm = max(mm, float(np.linalg.norm(w - (w @ z) * z)))
        T = F[-1] @ self.T_tool
        mm = max(mm, float(np.linalg.norm(T[:3, 3] - tcp0[:3, 3])))
        deg = max(deg, math.degrees(float(np.linalg.norm(rotation_error(T[:3, :3], tcp0[:3, :3])))))
        return mm, deg

    @property
    def dh_matches_cad(self):
        return self.dh_mismatch[0] <= DH_TOL_MM and self.dh_mismatch[1] <= DH_TOL_DEG

    def set_rail_options(self, mode=RAIL_FREE, max_travel=0.0):
        """Tuỳ chọn trục ngoài khi giải động học ngược; max_travel (mm) = quãng ray tối đa mỗi lần giải, 0 = không giới hạn"""
        self.rail_mode = mode if mode in RAIL_MODES else RAIL_FREE
        self.rail_max_travel = max(0.0, float(max_travel or 0.0))

    def _rail_window(self, x0, mode):
        """Giới hạn biến nội bộ cho 1 lần giải xuất phát từ x0: ray bị khoá hoặc chỉ được chạy quanh vị trí cũ"""
        lo, hi = self._lo.copy(), self._hi.copy()
        if mode == RAIL_LOCKED:
            lo[0] = hi[0] = x0[0]
        elif self.rail_max_travel > 0:
            d = self.rail_max_travel / PRISMATIC_SCALE
            lo[0], hi[0] = max(lo[0], x0[0] - d), min(hi[0], x0[0] + d)
        return lo, hi

    def _gap(self, target_pos, rail_lo, rail_hi):
        """Như out_of_reach nhưng ray chỉ được chạy trong [rail_lo, rail_hi] (biến nội bộ)"""
        if rail_lo == self._lo[0] and rail_hi == self._hi[0]:
            return self.out_of_reach(target_pos)
        x = self._lo.copy()
        x[0] = rail_lo
        a = self._fk(x, need_frames=True)[3][1]
        x[0] = rail_hi
        b = self._fk(x, need_frames=True)[3][1]
        p = np.asarray(target_pos, dtype=float)
        ab = b - a
        s = np.clip((p - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0) if ab @ ab > 0 else 0.0
        return float(np.linalg.norm(p - (a + s * ab)) - self._reach)

    def reach_gap(self, target_pos, q_init=None):
        """Khoảng cách (mm) điểm đích nằm ngoài vùng với tới, có tính tuỳ chọn trục ngoài; <= 0: có thể với tới"""
        if q_init is None or (self.rail_mode == RAIL_FREE and self.rail_max_travel <= 0):
            return self.out_of_reach(target_pos)
        x0 = np.clip(self.to_internal(q_init), self._lo, self._hi)
        mode = RAIL_LOCKED if self.rail_mode == RAIL_LOCKED else RAIL_FREE
        lo, hi = self._rail_window(x0, mode)
        return self._gap(target_pos, lo[0], hi[0])

    def set_limits(self, limits):
        """Đổi giới hạn khớp (vd. người dùng thu hẹp hành trình ray GX ở trang Setting)"""
        self.limits = {i: tuple(limits[i]) for i in JOINT_IDS}
        self._lo = self.to_internal({i: self.limits[i][0] for i in JOINT_IDS})
        self._hi = self.to_internal({i: self.limits[i][1] for i in JOINT_IDS})
        # Gốc trục J1 chỉ chạy trên một đoạn thẳng theo hành trình ray GX (dùng để kiểm tra tầm với)
        rail = [self._lo.copy(), self._lo.copy()]
        rail[1][0] = self._hi[0]
        self._rail_a, self._rail_b = (self._fk(x, need_frames=True)[3][1] for x in rail)

    def out_of_reach(self, target_pos):
        """Khoảng cách (mm) điểm đích nằm ngoài vùng với tới; <= 0 nghĩa là có thể với tới"""
        p = np.asarray(target_pos, dtype=float)
        ab = self._rail_b - self._rail_a
        s = np.clip((p - self._rail_a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0)
        return float(np.linalg.norm(p - (self._rail_a + s * ab)) - self._reach)

    # ---------------------------------------------------------
    # CHUYỂN ĐỔI BIẾN KHỚP <-> BIẾN NỘI BỘ
    # ---------------------------------------------------------
    @staticmethod
    def to_internal(q):
        return np.array([q[2] / PRISMATIC_SCALE] + [math.radians(q[i]) for i in JOINT_IDS[1:]])

    @staticmethod
    def to_joint(x):
        q = {2: float(x[0] * PRISMATIC_SCALE)}
        q.update({i: math.degrees(x[k]) for k, i in enumerate(JOINT_IDS) if k > 0})
        return q

    # ---------------------------------------------------------
    # ĐỘNG HỌC THUẬN (Robot3DMixin.compute_link_matrices dùng chung hàm link_matrices)
    # ---------------------------------------------------------
    def dh_link(self, k, x):
        """Ma trận A của khớp k (0 = GX: d là biến; 1..6 = J1..J6: θ là biến) theo biến nội bộ x"""
        th, d, a, al = self.dh[k]
        if k == 0: return dh_matrix(th, d + x[0] * PRISMATIC_SCALE, a, al)
        return dh_matrix(th + x[k], d, a, al)

    def _prepare_links(self):
        """Hằng số của bảng DH để tính cùng lúc 7 ma trận A_i (gọi lại khi đổi bảng DH)"""
        th0, d0, a, al = (np.array(c, dtype=float) for c in zip(*self.dh))
        self._th0, self._d0, self._a = th0, d0, a
        self._ca, self._sa = np.cos(al), np.sin(al)
        self._revolute = np.array([0.0] + [1.0] * (N_JOINTS - 1))    # GX: d là biến; J1..J6: θ là biến
        A = np.zeros((N_JOINTS, 4, 4))
        A[:, 2, 1], A[:, 2, 2], A[:, 3, 3] = self._sa, self._ca, 1.0
        self._A_const = A
        self._jpz = np.array([jp[2] for jp in self._joint_pt])     # Gốc khớp k = gốc F(k) + jpz_k·z(k)

    def _links(self, x):
        """7 ma trận A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i) theo biến nội bộ x, tính cùng lúc (7x4x4)"""
        th = self._th0 + self._revolute * x
        ct, st = np.cos(th), np.sin(th)
        A = self._A_const.copy()
        A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 0, 3] = ct, -st * self._ca, st * self._sa, self._a * ct
        A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 1, 3] = st, ct * self._ca, -ct * self._sa, self._a * st
        A[:, 2, 3] = self._d0
        A[0, 2, 3] += x[0] * PRISMATIC_SCALE
        return A

    def _fk(self, x, need_frames=False):
        """x nội bộ -> (R_tcp 3x3, p_tcp, trục khớp Z (7x3), gốc khớp O (7x3)); T = T_base·A1…A7·T_tool"""
        A = self._links(x)
        T = self.T_base
        if not need_frames:
            for k in range(N_JOINTS):
                T = T @ A[k]
            T = T @ self.T_tool
            return T[:3, :3], T[:3, 3], None, None
        F = np.empty((N_JOINTS, 4, 4))                   # F[k] = hệ F(k-1) (đánh số DH): z của nó là trục khớp k
        for k in range(N_JOINTS):
            F[k] = T
            T = T @ A[k]
        T = T @ self.T_tool
        Z = F[:, :3, 2]
        return T[:3, :3], T[:3, 3], Z, F[:, :3, 3] + self._jpz[:, None] * Z

    def tcp_pose(self, q):
        """q {khớp: giá trị} -> ma trận TCP 4x4"""
        R, p, _, _ = self._fk(self.to_internal(q))
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
        return T

    def link_matrices(self, q):
        """q -> {khâu 2..8: ma trận 4x4 đặt file STL} = hệ DH của khâu · hằng số đưa về hệ khâu CAD"""
        A = self._links(self.to_internal(q))
        T, out = self.T_base, {}
        for k, i in enumerate(JOINT_IDS):
            T = T @ A[k]
            out[i] = T @ self._link_fix[k]
        return out

    # ---------------------------------------------------------
    # JACOBIAN HÌNH HỌC 6x7 theo biến nội bộ (FK + Jacobian trong 1 lần duyệt)
    # ---------------------------------------------------------
    def _jacobian(self, x):
        R, p, Z, O = self._fk(x, need_frames=True)
        J = np.zeros((6, N_JOINTS))
        J[:3, 0] = Z[0] * PRISMATIC_SCALE              # Khớp tịnh tiến: chỉ đóng góp vận tốc dài
        z, w = Z[1:], p - O[1:]                        # Khớp quay: z × (p_tcp - o), viết tay cho nhanh
        J[0, 1:] = z[:, 1] * w[:, 2] - z[:, 2] * w[:, 1]
        J[1, 1:] = z[:, 2] * w[:, 0] - z[:, 0] * w[:, 2]
        J[2, 1:] = z[:, 0] * w[:, 1] - z[:, 1] * w[:, 0]
        J[3:, 1:] = z.T
        return J, R, p

    def jacobian(self, q):
        """Jacobian theo đơn vị người dùng (mm/mm cho GX, mm/rad và rad/rad cho khớp quay) + TCP 4x4"""
        J, R, p = self._jacobian(self.to_internal(q))
        J[:, 0] /= PRISMATIC_SCALE
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
        return J, T

    # ---------------------------------------------------------
    # BƯỚC GIẢI DLS DÙNG CHUNG
    # ---------------------------------------------------------
    def _task(self, J, R, p, target_pos, R_tgt):
        """
        Jacobian và sai số của nhiệm vụ, mọi hàng cùng đơn vị mm:
          chỉ vị trí  : J_P (3 hàng đầu), e = p_d - p
          vị trí + hướng: J_w = W·J, e_w = W·[p_d - p; e_O], W = diag(1, 1, 1, w_O, w_O, w_O)
        Trả về (J nhiệm vụ, e, |e_P| mm, |e_O| rad)
        """
        e_pos = target_pos - p
        if R_tgt is None:
            return J[:3], e_pos, float(np.linalg.norm(e_pos)), 0.0
        e_rot = rotation_error(R, R_tgt)
        Jw = J.copy()
        Jw[3:] *= ORI_WEIGHT
        return (Jw, np.concatenate([e_pos, ORI_WEIGHT * e_rot]),
                float(np.linalg.norm(e_pos)), float(np.linalg.norm(e_rot)))

    def _dls_step(self, J, e, x, lo=None, hi=None, rail_weight=1.0, damp=IK_DAMPING):
        """
        Một bước DLS trên Jacobian nhiệm vụ J (cùng đơn vị với e, xem _task), qua 1 lần SVD J = U·diag(σ)·Vᵀ:
          dx = Jᵀ(JJᵀ + λ²I)⁻¹e = V·diag(σ_i / (σ_i² + λ²))·Uᵀe
          λ² = λ_min² (+ (1 - (σ_min/ε)²)·λ_max² khi σ_min < ε: gần kỳ dị thì giảm chấn tăng dần), damp = (λ_min, λ_max, ε)
        Khớp đang chạm giới hạn mà bị đẩy ra ngoài -> khoá (bỏ cột khỏi J) rồi giải lại.
        lo, hi: giới hạn của lần giải này (mặc định giới hạn khớp); ray có lo = hi -> ray bị khoá ngay từ đầu.
        rail_weight > 1: bước ray "đắt" hơn (giải theo biến ray đã chia trọng số) -> tay máy được ưu tiên.
        Trả về (dx, (σ, Vᵀ, λ²) để chiếu không gian null, free: 1 = khớp tự do, 0 = bị khoá)
        """
        lo = self._lo if lo is None else lo
        hi = self._hi if hi is None else hi
        if rail_weight != 1.0:
            J = J.copy()
            J[:, 0] /= rail_weight
        free = np.ones(N_JOINTS)
        if hi[0] - lo[0] < 1e-12:
            free[0] = 0.0
        at_lo, at_hi = x <= lo + 1e-9, x >= hi - 1e-9
        at_limit = bool(at_lo.any() or at_hi.any())
        for _ in range(3):
            U, s, Vt = np.linalg.svd(J * free, full_matrices=False)
            lam2 = damping(s[-1], damp)
            dx = Vt.T @ (s / (s * s + lam2) * (U.T @ e))
            if not at_limit: break
            blocked = (free > 0) & ((at_lo & (dx < 0)) | (at_hi & (dx > 0)))
            if not blocked.any(): break
            free[blocked] = 0.0
        if rail_weight != 1.0:
            dx[0] /= rail_weight
        return dx, (s, Vt, lam2), free

    @staticmethod
    def _null_step(g, svd, free):
        """Chiếu g vào không gian null của J (khớp tự do): (I - J^#·J)·g, J^# = Jᵀ(JJᵀ + λ²I)⁻¹"""
        s, Vt, lam2 = svd
        return (g - Vt.T @ (s * s / (s * s + lam2) * (Vt @ g))) * free

    # ---------------------------------------------------------
    # ĐỘNG HỌC NGƯỢC TOÀN CỤC (đi tới 1 điểm bất kỳ)
    # ---------------------------------------------------------
    def inverse(self, target_pos, target_rot=None, q_init=None, restarts=16, seed=0, rail_mode=None, **kw):
        """
        target_pos : (x, y, z) mm của TCP trong hệ gốc
        target_rot : ma trận xoay 3x3 của TCP, hoặc None nếu chỉ cần tới vị trí
        q_init     : {khớp: giá trị} điểm xuất phát (thường là tư thế hiện tại -> nghiệm gần, chuyển động mượt)
        restarts   : số lần thử lại từ điểm xuất phát ngẫu nhiên nếu lần đầu không hội tụ
                     (mỗi lần thử kẹt sẽ dừng sớm sau STALL_ITERS vòng, nên điểm không tới được vẫn báo trong ~0,3 s)
        rail_mode  : tuỳ chọn trục ngoài (RAIL_FREE / RAIL_ARM_FIRST / RAIL_LOCKED), mặc định theo set_rail_options
        Trả về (q {khớp: giá trị}, thành công, sai số vị trí mm, sai số hướng °)
        """
        q_init = q_init or {i: 0.0 for i in JOINT_IDS}
        x0 = np.clip(self.to_internal(q_init), self._lo, self._hi)
        mode = rail_mode or self.rail_mode
        if mode == RAIL_ARM_FIRST:
            # Bước 1: giữ ray đứng yên, chỉ giải 6 khớp quay; được thì dừng
            best = self._inverse_window(x0, *self._rail_window(x0, RAIL_LOCKED), target_pos, target_rot,
                                        min(restarts, 6), seed, kw)
            if best[1]:
                return best
            # Bước 2: tay máy không tự với tới -> cho ray chạy (trong quãng tối đa nếu có đặt)
            cand = self._inverse_window(x0, *self._rail_window(x0, RAIL_FREE), target_pos, target_rot,
                                        restarts, seed, kw)
            return cand if cand[1] or cand[2] < best[2] else best
        return self._inverse_window(x0, *self._rail_window(x0, mode), target_pos, target_rot, restarts, seed, kw)

    def _inverse_window(self, x0, lo, hi, target_pos, target_rot, restarts, seed, kw):
        """Giải với giới hạn lo, hi của lần giải này (ray có thể bị khoá / bị giới hạn quãng chạy)"""
        gap = self._gap(target_pos, lo[0], hi[0])
        if gap > 0:
            # Chắc chắn không tới được -> trả về ngay, không tốn thời gian lặp + khởi động lại
            return self.to_joint(x0), False, gap, float("nan")
        best = self._solve(x0, target_pos, target_rot, lo=lo, hi=hi, **kw)
        rng = np.random.default_rng(seed)
        span = hi - lo
        for k in range(restarts):
            if best[1]: break
            # Lần đầu nhiễu nhỏ quanh tư thế hiện tại, sau đó rộng dần ra toàn vùng làm việc
            spread = min(1.0, 0.15 * (k + 1))
            x_try = np.clip(x0 + rng.uniform(-1, 1, N_JOINTS) * span * spread, lo, hi)
            cand = self._solve(x_try, target_pos, target_rot, lo=lo, hi=hi, **kw)
            if cand[1] or cand[2] + cand[3] < best[2] + best[3]:
                best = cand
        return best

    def _solve(self, x, target_pos, target_rot=None, max_iter=200, pos_tol=0.05, rot_tol=1e-3,
               max_step=0.2, null_gain=0.05, lo=None, hi=None):
        target_pos = np.asarray(target_pos, dtype=float)
        R_tgt = None if target_rot is None else np.asarray(target_rot, dtype=float)
        lo = self._lo if lo is None else lo
        hi = self._hi if hi is None else hi
        mid, span = (lo + hi) / 2, np.maximum(hi - lo, 1e-9)
        best, stall = np.inf, 0
        for it in range(max_iter + 1):
            J, R, p = self._jacobian(x)
            Jt, e, pos_err, rot_err = self._task(J, R, p, target_pos, R_tgt)
            # Sai số luôn là của chính x được trả về (kể cả khi hết số vòng)
            if (pos_err < pos_tol and rot_err < rot_tol) or it == max_iter:
                break
            # Không còn tiến triển (cực tiểu cục bộ, dao động qua lại ở giới hạn khớp) -> dừng, thử điểm xuất phát khác
            err = float(np.linalg.norm(e))
            if err < best * (1 - 1e-3):
                best, stall = err, 0
            else:
                stall += 1
                if stall >= STALL_ITERS:
                    break
            dx, svd, free = self._dls_step(Jt, e, x, lo, hi)
            # Bậc dư: kéo khớp về giữa giới hạn trong không gian null, chỉ khi đã gần đích
            # Chỉ dùng khi giải vị trí (dư 4 bậc); giải cả hướng chỉ dư 1 bậc: không giúp hội tụ thêm mà kéo nghiệm
            # ra xa tư thế xuất phát (nghiệm chuẩn cực tiểu là nghiệm gần nhất -> robot chạy tới ít đổi tư thế nhất)
            if null_gain and R_tgt is None and pos_err < 5.0:
                dx += self._null_step(null_gain * (mid - x) / span, svd, free)
            scale = np.max(np.abs(dx)) / max_step
            if scale > 1: dx /= scale
            x = np.clip(x + dx, lo, hi)
        ok = pos_err < pos_tol * 2 and rot_err < rot_tol * 2
        return self.to_joint(x), ok, pos_err, math.degrees(rot_err)

    # ---------------------------------------------------------
    # BƯỚC ĐIỀU KHIỂN THỜI GIAN THỰC (nhấn giữ nút X/Y/Z/RX/RY/RZ)
    # ---------------------------------------------------------
    def jog_step(self, q, target_T, iters=6, max_joint_step_deg=2.0, rail_mode=None):
        """
        Đưa TCP từ tư thế q về tư thế target_T (rất gần) theo kiểu điều khiển tốc độ:
        không thêm chuyển động thừa ở bậc dư, mỗi khớp đi tối đa max_joint_step_deg mỗi lần gọi,
        gần điểm kỳ dị thì đi chậm lại. Luôn trả về tư thế tốt nhất đạt được.
        Tuỳ chọn trục ngoài: khoá ray -> ray đứng yên; ưu tiên tay máy -> bước ray nhân trọng số RAIL_WEIGHT.
        Trả về (q mới, sai số vị trí mm, sai số hướng °)
        """
        x = self.to_internal(q)
        target_pos, R_tgt = target_T[:3, 3], target_T[:3, :3]
        budget = math.radians(max_joint_step_deg)
        x_start = x.copy()
        mode = rail_mode or self.rail_mode
        lo, hi = self._lo, self._hi
        if mode == RAIL_LOCKED:
            lo, hi = self._rail_window(np.clip(x, self._lo, self._hi), RAIL_LOCKED)
        weight = RAIL_WEIGHT if mode == RAIL_ARM_FIRST else 1.0
        current = False                                  # Sai số đang có là của x hiện tại?
        for _ in range(iters):
            J, R, p = self._jacobian(x)
            Jt, e, pos_err, rot_err = self._task(J, R, p, target_pos, R_tgt)
            current = True
            if pos_err < 0.01 and rot_err < 1e-4:
                break
            # Giới hạn tổng bước khớp trong 1 chu kỳ (giới hạn tốc độ khớp)
            room = budget - np.max(np.abs(x - x_start))
            if room <= 1e-9: break
            dx, *_ = self._dls_step(Jt, e, x, lo, hi, rail_weight=weight, damp=JOG_DAMPING)
            scale = np.max(np.abs(dx)) / room
            if scale > 1: dx /= scale
            x = np.clip(x + dx, lo, hi)
            current = False
        if not current:
            R, p, _, _ = self._fk(x)
            pos_err = float(np.linalg.norm(target_pos - p))
            rot_err = float(np.linalg.norm(rotation_error(R, R_tgt)))
        return self.to_joint(x), pos_err, math.degrees(rot_err)

def sync_dh_table():
    """
    Giữ config/dh_table.xml đi theo config/robot_config.xml; phần mềm gọi 1 lần lúc mở, trước khi tạo bộ động học.
    Ghi bảng lập từ robot_config.xml (kèm dấu source_hash của cấu hình) khi:
      - chưa có file                                                    -> "created"
      - file đọc lỗi (bản cũ chép sang dh_table.xml.bak)                -> "rebuilt"
      - robot_config.xml đã đổi sau lần lập bảng: dấu khác và bảng lệch
        mô hình CAD (bản cũ chép sang dh_table.xml.bak)                 -> "updated"
      - bảng vẫn khớp CAD nhưng chưa có dấu / dấu cũ                    -> "stamped" (chỉ ghi thêm dấu)
    Dấu trùng cấu hình hiện tại -> giữ nguyên file, kể cả bảng sửa tay ("ok"). Không ghi được (thư mục chỉ đọc)
    -> "write_failed": lần chạy này vẫn dùng bảng lập từ robot_config.xml trong bộ nhớ.
    Trả về {"action", "backup", "error", "mismatch": (mm, °) của bảng cũ so với CAD}
    """
    kin = RobotKinematics()
    path = dh_table_path()
    try:
        old_hash = (load_dh_table() or {}).get("source_hash")
    except ValueError:
        old_hash = None
    res = {"action": "ok", "backup": None, "error": kin.dh_error, "mismatch": kin.dh_file_mismatch}
    if kin.dh_source == "file" and old_hash == kin.config_hash:
        return res
    if not os.path.isfile(path):
        res["action"] = "created"
    elif kin.dh_error:
        res["action"] = "rebuilt"
    elif kin.dh_stale:
        res["action"] = "updated"
    else:
        res["action"] = "stamped"
    t, axes, link_names, _ = load_robot_config()
    table, T_base, T_tool = cad_dh_table(t, {i: axes.get(i, 'z') for i in JOINT_IDS})
    try:
        if res["action"] in ("rebuilt", "updated"):
            res["backup"] = path + DH_BACKUP_SUFFIX
            shutil.copyfile(path, res["backup"])
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(dh_table_xml(table, T_base, T_tool, link_names, kin.config_hash))
    except OSError as e:
        res.update(action="write_failed", backup=None, error=str(e))
    return res

@lru_cache(maxsize=None)
def get_kinematics():
    """1 bộ động học dùng chung cho mọi trang (cấu hình robot chỉ đọc 1 lần); theo giới hạn khớp đang áp dụng"""
    kin = RobotKinematics()
    from kinematics.joint_limits import joint_limits     # import tại chỗ: joint_limits -> user_settings -> control_robot
    limits = joint_limits()
    kin.set_limits(limits.limits())
    kin.set_rail_options(limits.rail_mode, limits.rail_max_travel)
    limits.changed.connect(lambda: kin.set_limits(limits.limits()))
    limits.rail_ik_changed.connect(lambda: kin.set_rail_options(limits.rail_mode, limits.rail_max_travel))
    return kin

def damping(s_min, damp=IK_DAMPING):
    """Hệ số giảm chấn λ² theo giá trị kỳ dị nhỏ nhất σ_min (mm) của Jacobian nhiệm vụ; damp = (λ_min, λ_max, ε)"""
    lam_min, lam_max, eps = damp
    lam2 = lam_min * lam_min
    if s_min < eps:
        lam2 += (1 - (s_min / eps) ** 2) * lam_max * lam_max
    return lam2

def rotation_error(R_cur, R_tgt):
    """
    Vector sai số hướng e_O = ϑ·k (rad, hệ gốc) để xoay R_cur thành R_tgt: R_e = R_tgt·R_curᵀ = Rot(k, ϑ),
      v = (r32 - r23, r13 - r31, r21 - r12) = 2·sinϑ·k,  ϑ = atan2(|v|/2, (r11 + r22 + r33 - 1)/2)
    (atan2 chính xác ở mọi góc, kể cả góc rất nhỏ nơi arccos mất độ chính xác)
    """
    R_err = R_tgt @ R_cur.T
    v = np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
    sin2 = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])         # = 2·sinϑ
    angle = math.atan2(0.5 * sin2, (R_err[0, 0] + R_err[1, 1] + R_err[2, 2] - 1) / 2)
    if angle < 1e-6:
        return 0.5 * v                                                  # ϑ/sinϑ ≈ 1
    if math.pi - angle < 1e-6:
        # Gần 180°: lấy trục từ phần đối xứng của ma trận
        axis = np.sqrt(np.clip((np.diag(R_err) + 1) / 2, 0, None))
        k = int(np.argmax(axis))
        axis[(k + 1) % 3] *= np.sign(R_err[k, (k + 1) % 3] + R_err[(k + 1) % 3, k]) or 1
        axis[(k + 2) % 3] *= np.sign(R_err[k, (k + 2) % 3] + R_err[(k + 2) % 3, k]) or 1
        return angle * axis / np.linalg.norm(axis)
    return angle * v / sin2

def rpy_to_matrix(rx, ry, rz):
    """Góc RX, RY, RZ (°) -> ma trận xoay 3x3 (thứ tự Rz·Ry·Rx)"""
    return (z_rotation_matrix(rz) @ y_rotation_matrix(ry) @ x_rotation_matrix(rx))[:3, :3]

def matrix_to_rpy(R):
    """Ma trận xoay 3x3 -> (RX, RY, RZ) độ, cùng quy ước với rpy_to_matrix"""
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-6:
        rx, ry, rz = math.atan2(R[2, 1], R[2, 2]), math.atan2(-R[2, 0], sy), math.atan2(R[1, 0], R[0, 0])
    else:
        rx, ry, rz = math.atan2(-R[1, 2], R[1, 1]), math.atan2(-R[2, 0], sy), 0.0
    return tuple(math.degrees(a) for a in (rx, ry, rz))

# ==========================================
# QUỸ ĐẠO KHỚP ĐỒNG BỘ: 7 khớp cùng xuất phát và cùng tới đích
# ==========================================
def synchronized_trajectory(q_start, q_goal, max_speed=25.0, dt=0.02, rail_speed=None,
                            max_acc=360.0, rail_acc=600.0):
    """
    Nội suy từ q_start tới q_goal ({khớp: giá trị}).
    Thời gian chạy do khớp "chậm nhất" quyết định: khớp quay giới hạn max_speed (°/s) và max_acc (°/s²),
    ray GX giới hạn rail_speed (mm/s) và rail_acc (mm/s²);
    các khớp còn lại chạy chậm hơn theo tỉ lệ để tới đích cùng lúc.
    Dùng profile smoothstep bậc 5 -> vận tốc và gia tốc bằng 0 ở hai đầu (chạy êm).
    Trả về danh sách {khớp: giá trị} theo từng bước dt giây.
    """
    rail_speed = max_speed if rail_speed is None else rail_speed
    rail_acc = max_acc if rail_acc is None else rail_acc
    rail = JOINT_IDS[0]
    # Smoothstep bậc 5 có max |ds/dt| = 1.875 và max |d²s/dt²| = 10/√3.
    # Tính thời lượng từ CẢ trần tốc độ và gia tốc để các quãng ngắn không bị tầng điều khiển phần cứng
    # phải kìm gia tốc đột ngột, làm lệnh thực chạy tụt lại quỹ đạo Program.
    duration = dt
    for i in JOINT_IDS:
        dist = abs(q_goal[i] - q_start[i])
        vmax = rail_speed if i == rail else max_speed
        amax = rail_acc if i == rail else max_acc
        duration = max(duration,
                       1.875 * dist / max(vmax, 1e-9),
                       math.sqrt((10.0 / math.sqrt(3.0)) * dist / max(amax, 1e-9)))
    steps = max(1, int(np.ceil(duration / dt)))
    path = []
    for k in range(1, steps + 1):
        s = k / steps
        s = 10 * s**3 - 15 * s**4 + 6 * s**5
        path.append({i: q_start[i] + (q_goal[i] - q_start[i]) * s for i in JOINT_IDS})
    return path
