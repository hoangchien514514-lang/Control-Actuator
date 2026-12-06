#!/usr/bin/env python3
"""
TÍNH ĐỘNG HỌC TỪNG BƯỚC – in mọi đại lượng trung gian, dùng đúng bộ tính của phần mềm (kinematics/control_robot.py)
Công thức và ký hiệu: docs/Dong_hoc_thuan_nguoc_7_truc.docx

  python tools/kinematics_steps.py fk 200 30 45 -60 30 45 0
      Động học thuận: GX (mm), J1 … J6 (°) -> bảng DH, từng ma trận A_i và T_i, tư thế TCP và ma trận Jacobian
  python tools/kinematics_steps.py ik 350 150 450 --start 200 30 45 -60 30 45 0
      Động học ngược chỉ vị trí X Y Z (mm): kiểm tra tầm với, từng vòng lặp DLS
  python tools/kinematics_steps.py ik 350 150 450 --rpy 0 90 0 --start 200 30 45 -60 30 45 0
      Động học ngược cả vị trí và hướng (RX RY RZ, °, thứ tự Rz·Ry·Rx)
  python tools/kinematics_steps.py ik 100 750 300 --start 200 30 45 -60 30 45 0 --rail arm_first --travel 80
      Ray GX khi giải: --rail free | arm_first (ưu tiên tay máy) | locked (khoá ray), --travel quãng tối đa (mm)
  python tools/kinematics_steps.py fk 200 30 45 -60 30 45 0 --poe
      Thêm động học thuận theo tích hàm mũ (PoE, trục vít lấy từ config/robot_config.xml) và phương trình gốc dạng đóng,
      so với kết quả theo DH
  python tools/kinematics_steps.py ika --pose 250 45 30 -45 20 60 30
  python tools/kinematics_steps.py ika 117.187 247.672 468.670 --rpy 95.129 32.401 107.659 --gx 250
      Động học ngược giải tích khi cố định ray GX: điểm cổ tay, từng bước q1 → q5, q6, q2+q3+q4 → q3, q2, q4 và mọi nghiệm
      (tối đa 8: vai, cổ tay, khuỷu); --pose lấy đích là TCP của một tư thế (ray giữ đúng GX của tư thế đó)

Thêm --json <file> để lưu toàn bộ số liệu. Giới hạn khớp lấy theo hành trình vật lý trong config/robot_config.xml.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from kinematics.control_robot import (RobotKinematics, JOINT_IDS, PRISMATIC_SCALE, dh_matrix,   # noqa: E402
                                      ORI_WEIGHT, IK_DAMPING, STALL_ITERS, matrix_to_rpy, rpy_to_matrix,
                                      cad_model, rotation_error)
from kinematics.robot_model import load_robot_config                                          # noqa: E402

NAMES = ["GX", "J1", "J2", "J3", "J4", "J5", "J6"]

# ==========================================
# ĐỘNG HỌC THUẬN TỪNG BƯỚC THEO DH (cùng thứ tự phép tính với RobotKinematics._fk)
# ==========================================
def fk_steps(kin, q):
    x = kin.to_internal(q)
    T, steps = kin.T_base, []
    for k, i in enumerate(JOINT_IDS):
        th0, d0, a, al = kin.dh[k]
        th = th0 + (x[k] if k else 0.0)                         # J1..J6: θ = q + offset
        d = d0 + (x[0] * PRISMATIC_SCALE if k == 0 else 0.0)    # GX: d = q + offset
        z = T[:3, 2].copy()                                     # Trục khớp k = z của hệ F(k-1)
        o = T[:3, :3] @ kin._joint_pt[k] + T[:3, 3]             # Gốc khớp k theo CAD (một điểm trên trục)
        A = dh_matrix(th, d, a, al)
        T_prev, T = T, T @ A
        steps.append({"name": NAMES[k], "value": q[i], "theta": th, "d": d, "a": a, "alpha": al,
                      "A": A, "T_prev": T_prev, "T": T, "z": z, "o": o})
    T_E = T @ kin.T_tool
    R_E, p_E = T_E[:3, :3], T_E[:3, 3]
    R_chk, p_chk, _, _ = kin._fk(x)
    assert np.allclose(R_chk, R_E) and np.allclose(p_chk, p_E), "fk_steps lệch với RobotKinematics._fk"
    return steps, R_E, p_E

def jacobian_steps(kin, q):
    """Cột Jacobian theo đơn vị người dùng: GX [z; 0], khớp quay [z × (p_E − o); z]"""
    steps, _, p_E = fk_steps(kin, q)
    cols = []
    for k, s in enumerate(steps):
        if k == 0:
            cols.append(np.concatenate([s["z"], np.zeros(3)]))
        else:
            cols.append(np.concatenate([np.cross(s["z"], p_E - s["o"]), s["z"]]))
    J = np.array(cols).T
    J_ref, _ = kin.jacobian(q)
    assert np.allclose(J, J_ref), "jacobian_steps lệch với RobotKinematics.jacobian"
    return J

# ==========================================
# ĐỘNG HỌC NGƯỢC TỪNG VÒNG LẶP (cùng thuật toán với RobotKinematics._solve)
# ==========================================
def reach_check(kin, target_pos):
    p = np.asarray(target_pos, dtype=float)
    a, b = kin._rail_a, kin._rail_b
    ab = b - a
    s = float(np.clip((p - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0))
    closest = a + s * ab
    dist = float(np.linalg.norm(p - closest))
    return {"a": a, "b": b, "s": s, "closest": closest, "dist": dist, "reach": kin._reach,
            "gap": dist - kin._reach, "gap_code": kin.out_of_reach(p)}

def ik_trace(kin, target_pos, target_rot=None, q_init=None, max_iter=200, pos_tol=0.05, rot_tol=1e-3,
             max_step=0.2, null_gain=0.05, rail_mode="free"):
    """Một lần giải từ q_init; rail_mode "locked" hoặc quãng tối đa (set_rail_options) thu hẹp giới hạn ray"""
    target_pos = np.asarray(target_pos, dtype=float)
    R_tgt = None if target_rot is None else np.asarray(target_rot, dtype=float)
    x0 = np.clip(kin.to_internal(q_init or {i: 0.0 for i in JOINT_IDS}), kin._lo, kin._hi)
    lo, hi = kin._rail_window(x0, rail_mode)
    x = x0.copy()
    mid, span = (lo + hi) / 2, np.maximum(hi - lo, 1e-9)
    rows = 3 if R_tgt is None else 6
    iters, pos_err, rot_err = [], np.inf, np.inf
    best, stall = np.inf, 0
    for it in range(max_iter + 1):
        J, R, p = kin._jacobian(x)
        Jt, e, pos_err, rot_err = kin._task(J, R, p, target_pos, R_tgt)      # J_w = W·J, e_w = W·e
        rec = {"k": it, "x": x.copy(), "q": kin.to_joint(x), "p": p.copy(), "R": R.copy(),
               "pos_err": pos_err, "rot_err": rot_err, "done": False, "stop": None}
        if pos_err < pos_tol and rot_err < rot_tol:
            rec["done"] = True
            iters.append(rec)
            break
        if it == max_iter:
            rec["stop"] = "max_iter"
            iters.append(rec)
            break
        err = float(np.linalg.norm(e))
        if err < best * (1 - 1e-3):
            best, stall = err, 0
        else:
            stall += 1
            if stall >= STALL_ITERS:
                rec["stop"] = "stall"
                iters.append(rec)
                break
        dx, (sv, Vt, lam2), free = kin._dls_step(Jt, e, x, lo, hi)
        rec.update({"J": Jt.copy(), "e": e.copy(), "sv": sv, "lam2": lam2, "dx_dls": dx.copy(),
                    "free": free.copy(), "dx_null": None})
        if null_gain and R_tgt is None and pos_err < 5.0:
            dn = kin._null_step(null_gain * (mid - x) / span, (sv, Vt, lam2), free)
            dx = dx + dn
            rec["dx_null"] = dn
        scale = np.max(np.abs(dx)) / max_step
        rec["scale"] = scale
        if scale > 1:
            dx = dx / scale
        rec["dx"] = dx.copy()
        x = np.clip(x + dx, lo, hi)
        iters.append(rec)
    ok = pos_err < pos_tol * 2 and rot_err < rot_tol * 2
    q_ref, ok_ref, _, _ = kin._solve(x0, target_pos, target_rot, max_iter=max_iter, pos_tol=pos_tol,
                                     rot_tol=rot_tol, max_step=max_step, null_gain=null_gain, lo=lo, hi=hi)
    q_out = kin.to_joint(x)
    assert ok == ok_ref and all(abs(q_out[i] - q_ref[i]) < 1e-9 for i in JOINT_IDS), "ik_trace lệch với _solve"
    return {"x0": x0, "iters": iters, "ok": ok, "q": q_out, "pos_err": pos_err, "rot_err_deg": math.degrees(rot_err),
            "rows": rows, "lo": lo, "hi": hi, "rail_mode": rail_mode}

# ==========================================
# ĐỘNG HỌC THUẬN THEO TÍCH HÀM MŨ (PoE): T = e^[S1]·q_GX · e^[S2]·q1 ⋯ e^[S7]·q6 · M
#   Trục vít S_i = (ω_i, v_i) lấy thẳng từ robot_config.xml ở tư thế 0: khớp quay v_i = −ω_i × r_i (r_i: gốc khớp),
#   ray GX ω = 0, v = phương ray; M = tư thế TCP ở tư thế 0
# ==========================================
def poe_model(kin):
    t = load_robot_config()[0]
    origins, dirs, M = cad_model(t, kin.axes)
    screws = []
    for k in range(len(JOINT_IDS)):
        w = np.zeros(3) if k == 0 else np.array(dirs[k], dtype=float)
        v = np.array(dirs[0], dtype=float) if k == 0 else -np.cross(w, origins[k])
        screws.append((w, v, np.array(origins[k], dtype=float)))
    return screws, M

def screw_exp(w, v, th):
    """e^[S]θ: phần xoay theo công thức Rodrigues; khớp tịnh tiến (ω = 0) là phép tịnh tiến θ·v"""
    T = np.eye(4)
    if not w.any():
        T[:3, 3] = v * th
        return T
    W = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    s, c = math.sin(th), math.cos(th)
    T[:3, :3] = np.eye(3) + s * W + (1 - c) * W @ W
    T[:3, 3] = (np.eye(3) * th + (1 - c) * W + (th - s) * W @ W) @ v
    return T

def poe_steps(kin, q):
    screws, M = poe_model(kin)
    T, steps = np.eye(4), []
    for k, (i, (w, v, r)) in enumerate(zip(JOINT_IDS, screws)):
        th = q[i] if k == 0 else math.radians(q[i])
        E = screw_exp(w, v, th)
        T = T @ E
        steps.append({"name": NAMES[k], "w": w, "v": v, "r": r, "E": E, "T": T.copy()})
    return steps, M, T @ M

# ==========================================
# PHƯƠNG TRÌNH GỐC DẠNG ĐÓNG VÀ ĐỘNG HỌC NGƯỢC GIẢI TÍCH KHI CỐ ĐỊNH RAY
#   Vị trí: p = (0, q_GX, 0) + ρ·r̂ + η·ĥ + h·ẑ, r̂ = (C1, S1, 0), ĥ = (S1, −C1, 0)
#     ρ = L2·S2 + L3·S23 + L4·S234 + L5·C234·S5, η = b + L5·C5, h = L1 + L2·C2 + L3·C23 + L4·C234 − L5·S234·S5
#   Hướng: R = Rz(q1)·Ry(q2+q3+q4)·Rz(q5)·Ry(q6)·Rx(90°)
#   Áp dụng cho cấu trúc hiện tại (J2, J3, J4 song song; J1, J5 theo z; ray theo y); kích thước lấy từ bảng DH và
#   được kiểm tra lại với RobotKinematics trước khi dùng
# ==========================================
def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])

def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])

def closed_params(kin):
    """Kích thước L1 … L5, b của phương trình gốc (từ bảng DH); None nếu robot không đúng cấu trúc của công thức"""
    dh = kin.dh
    P = {"L1": float(kin.T_base[2, 3] + dh[1][1]), "L2": float(dh[2][2]), "L3": float(dh[3][2]),
          "L4": float(dh[5][1]), "L5": float(-dh[6][1]), "b": float(-dh[4][1])}
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = {i: float(rng.uniform(*kin.limits[i])) for i in JOINT_IDS}
        Ta, Tb = closed_fk(P, q), kin.tcp_pose(q)
        if np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]) > 1e-6 or np.max(np.abs(Ta[:3, :3] - Tb[:3, :3])) > 1e-9:
            return None
    return P

def closed_fk(P, q):
    g = q[2]
    q1, q2, q3, q4, q5, q6 = (math.radians(q[i]) for i in JOINT_IDS[1:])
    C1, S1 = math.cos(q1), math.sin(q1)
    q23, q234 = q2 + q3, q2 + q3 + q4
    S5, C5 = math.sin(q5), math.cos(q5)
    rho = P["L2"] * math.sin(q2) + P["L3"] * math.sin(q23) + P["L4"] * math.sin(q234) + P["L5"] * math.cos(q234) * S5
    eta = P["b"] + P["L5"] * C5
    h = P["L1"] + P["L2"] * math.cos(q2) + P["L3"] * math.cos(q23) + P["L4"] * math.cos(q234) \
        - P["L5"] * math.sin(q234) * S5
    T = np.eye(4)
    T[:3, 3] = (C1 * rho + S1 * eta, g + S1 * rho - C1 * eta, h)
    T[:3, :3] = _rz(q1) @ _ry(q234) @ _rz(q5) @ _ry(q6) @ _rx(math.pi / 2)
    return T

def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def ik_analytic(P, T, g):
    """Mọi nghiệm (độ) với ray cố định tại g mm + các đại lượng trung gian của từng nhánh"""
    R, p = T[:3, :3], T[:3, 3]
    pw = p - P["L5"] * R[:, 2]                            # Bước 1: điểm cổ tay W
    xw, yw = pw[0], pw[1] - g
    rho_w, phi = math.hypot(xw, yw), math.atan2(yw, xw)
    info = {"pw": pw, "rho_w": rho_w, "phi": phi, "branches": [], "sols": []}
    if rho_w < P["b"]:
        return info                                       # W nằm trong hình trụ bán kính b quanh trục J1
    beta = math.asin(P["b"] / rho_w)
    for q1 in (_wrap(phi + beta), _wrap(phi + math.pi - beta)):     # Bước 2: hai nghiệm vai
        C1, S1 = math.cos(q1), math.sin(q1)
        N = _rz(-q1) @ R @ _rx(-math.pi / 2)              # Bước 3: N = Ry(q234)·Rz(q5)·Ry(q6)
        for sg5 in (1, -1):
            br = {"q1": q1, "N": N, "q5": sg5 * math.acos(float(np.clip(N[1, 1], -1, 1)))}
            info["branches"].append(br)
            S5 = math.sin(br["q5"])
            if abs(S5) < 1e-9:
                br["note"] = "kỳ dị cổ tay (S5 = 0)"
                continue
            br["q6"] = math.atan2(N[1, 2] / S5, N[1, 0] / S5)
            br["q234"] = q234 = math.atan2(N[2, 1] / S5, -N[0, 1] / S5)
            br["u"] = u = C1 * xw + S1 * yw - P["L4"] * math.sin(q234)       # Bước 4: chuỗi phẳng J2–J3–J4
            br["v"] = v = pw[2] - P["L1"] - P["L4"] * math.cos(q234)
            br["c3"] = c3 = (u * u + v * v - P["L2"] ** 2 - P["L3"] ** 2) / (2 * P["L2"] * P["L3"])
            if abs(c3) > 1 + 1e-12:
                br["note"] = "|C3| > 1: khuỷu không với tới"
                continue
            for sg3 in (1, -1):
                q3 = sg3 * math.acos(min(1.0, max(-1.0, c3)))
                q2 = math.atan2(u, v) - math.atan2(P["L3"] * math.sin(q3), P["L2"] + P["L3"] * math.cos(q3))
                q4 = q234 - q2 - q3
                sol = {2: g}
                sol.update({i: math.degrees(_wrap(a)) for i, a in zip(JOINT_IDS[1:], (q1, q2, q3, q4, br["q5"], br["q6"]))})
                info["sols"].append(sol)
    return info

# ==========================================
# IN RA MÀN HÌNH
# ==========================================
def vec(v, nd=3):
    return "(" + ", ".join(f"{c:.{nd}f}" for c in v) + ")"

def mat(M, nd=4, indent="      "):
    return "\n".join(indent + "[" + "  ".join(f"{c:>9.{nd}f}" for c in row) + " ]" for row in M)

def q_text(q):
    return ", ".join(f"{NAMES[k]}={q[i]:.3f}" for k, i in enumerate(JOINT_IDS))

def print_fk(kin, q):
    steps, R_E, p_E = fk_steps(kin, q)
    print("ĐỘNG HỌC THUẬN (Denavit–Hartenberg chuẩn) –", q_text(q))
    print("  A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i),  T_TCP = T_base·A_1·…·A_7·T_tool")
    print("  Bảng DH:", "config/dh_table.xml" if kin.dh_source == "file" else "lập từ config/robot_config.xml "
          "(chưa có / đọc lỗi config/dh_table.xml)")
    print(f"\n  {'i':>2s} {'khớp':>4s} {'θ_i':>16s} {'d_i (mm)':>16s} {'a_i (mm)':>9s} {'α_i':>8s}")
    for n, (s, (th0, d0, a, al)) in enumerate(zip(steps, kin.dh), 1):
        th = f"{math.degrees(th0):.3f}°" if n == 1 else f"q{n - 1} {math.degrees(th0):+.3f}°"
        d = f"d {d0:+.3f}" if n == 1 else f"{d0:.3f}"
        print(f"  {n:2d} {s['name']:>4s} {th:>16s} {d:>16s} {a:9.3f} {math.degrees(al):7.2f}°")
    print(f"\n  T_base =\n{mat(kin.T_base)}")
    for n, s in enumerate(steps, 1):
        kind = f"tịnh tiến, d = {s['value']:.3f} mm" if n == 1 else f"quay, q = {s['value']:.3f}°"
        print(f"\nBước {n} – {s['name']} ({kind}): θ = {math.degrees(s['theta']):.3f}°, d = {s['d']:.3f} mm, "
              f"a = {s['a']:.3f} mm, α = {math.degrees(s['alpha']):.2f}°")
        print(f"  A_{n} =\n{mat(s['A'])}")
        print(f"  T_{n} = T_{n - 1}·A_{n} =\n{mat(s['T'])}")
        print(f"  trục khớp z = {vec(s['z'], 4)}, gốc khớp o = {vec(s['o'])}")
    print(f"\nTCP: T_E = T_7·T_tool, T_tool =\n{mat(kin.T_tool)}")
    print("  p_E =", vec(p_E))
    print(f"  R_E =\n{mat(R_E)}")
    print("  RX, RY, RZ (°, thứ tự Rz·Ry·Rx) =", vec(matrix_to_rpy(R_E), 3))
    J = jacobian_steps(kin, q)
    print("\nJACOBIAN 6×7 (cột GX: mm/mm; khớp quay: mm/rad và rad/rad)")
    print("        " + "".join(f"{n:>10s}" for n in NAMES))
    for name, row in zip(["vx", "vy", "vz", "ωx", "ωy", "ωz"], J):
        print(f"  {name:4s}  " + "".join(f"{c:10.3f}" for c in row))
    return {"q": q, "steps": steps, "R_E": R_E, "p_E": p_E, "rpy": matrix_to_rpy(R_E), "J": J}

def print_poe(kin, q, T_dh):
    steps, M, T = poe_steps(kin, q)
    print("\nĐỘNG HỌC THUẬN THEO TÍCH HÀM MŨ (PoE) – T = e^[S1]·q_GX · e^[S2]·q1 ⋯ e^[S7]·q6 · M")
    print(f"  {'khớp':>4s} {'ω (trục khớp)':>22s} {'r (gốc khớp, mm)':>28s} {'v = −ω × r':>28s}")
    for s in steps:
        print(f"  {s['name']:>4s} {vec(s['w'], 3):>22s} {vec(s['r'], 2):>28s} {vec(s['v'], 2):>28s}")
    print(f"  M (TCP ở tư thế 0) =\n{mat(M)}")
    for n, s in enumerate(steps, 1):
        print(f"\n  e^[S{n}]·{'q_GX' if n == 1 else f'q{n - 1}'} ({s['name']}) =\n{mat(s['E'])}")
    print(f"\n  T_TCP (PoE) =\n{mat(T)}")
    dp, dr = np.linalg.norm(T[:3, 3] - T_dh[:3, 3]), np.linalg.norm(rotation_error(T[:3, :3], T_dh[:3, :3]))
    print(f"  So với DH: lệch vị trí {dp:.2e} mm, lệch hướng {dr:.2e} rad")
    P = closed_params(kin)
    if P is None:
        print("\nPhương trình gốc dạng đóng: robot không đúng cấu trúc của công thức (bỏ qua)")
        return {"poe_steps": steps, "M": M, "T_poe": T}
    Tc = closed_fk(P, q)
    print("\nPHƯƠNG TRÌNH GỐC DẠNG ĐÓNG –", ", ".join(f"{k} = {v:.2f} mm" for k, v in P.items()))
    print("  p = (0, q_GX, 0) + ρ·r̂ + η·ĥ + h·ẑ;  R = Rz(q1)·Ry(q2+q3+q4)·Rz(q5)·Ry(q6)·Rx(90°)")
    print("  p =", vec(Tc[:3, 3]), f"| lệch so với DH {np.linalg.norm(Tc[:3, 3] - T_dh[:3, 3]):.2e} mm, "
          f"hướng {np.max(np.abs(Tc[:3, :3] - T_dh[:3, :3])):.2e}")
    return {"poe_steps": steps, "M": M, "T_poe": T, "closed_params": P, "T_closed": Tc}

def print_ika(kin, T, g):
    P = closed_params(kin)
    print("ĐỘNG HỌC NGƯỢC GIẢI TÍCH – ray cố định tại q_GX =", f"{g:.3f} mm")
    if P is None:
        print("  Robot không đúng cấu trúc của lời giải (J2, J3, J4 song song; J1, J5 theo z; ray theo y): không áp dụng")
        return {"params": None}
    print("  Kích thước:", ", ".join(f"{k} = {v:.2f} mm" for k, v in P.items()))
    print("  Đích: p_d =", vec(T[:3, 3]), "mm, RX RY RZ =", vec(matrix_to_rpy(T[:3, :3]), 3), "°")
    info = ik_analytic(P, T, g)
    print(f"\nBước 1 – điểm cổ tay W = p_d − L5·a_d = {vec(info['pw'])} mm")
    print(f"Bước 2 – ρ_W = {info['rho_w']:.3f} mm, φ = {math.degrees(info['phi']):.3f}°", end="")
    if info["rho_w"] < P["b"]:
        print(f"  -> ρ_W < b = {P['b']:.2f} mm: không có nghiệm")
        return {"params": P, "info": info}
    print(f", arcsin(b/ρ_W) = {math.degrees(math.asin(P['b'] / info['rho_w'])):.3f}°")
    for br in info["branches"]:
        line = f"  q1 = {math.degrees(br['q1']):9.3f}°, q5 = {math.degrees(br['q5']):9.3f}°"
        if "q6" in br:
            line += (f", q6 = {math.degrees(br['q6']):9.3f}°, q2+q3+q4 = {math.degrees(br['q234']):9.3f}°, "
                     f"u = {br['u']:.3f}, v = {br['v']:.3f}, C3 = {br['c3']:.4f}")
        print(line + (f"  -> {br['note']}" if "note" in br else ""))
    print(f"\nNghiệm ({len(info['sols'])}):")
    for n, sol in enumerate(info["sols"], 1):
        Ts = kin.tcp_pose(sol)
        dp = np.linalg.norm(Ts[:3, 3] - T[:3, 3])
        dr = math.degrees(np.linalg.norm(rotation_error(Ts[:3, :3], T[:3, :3])))
        inside = all(kin.limits[i][0] - 1e-9 <= sol[i] <= kin.limits[i][1] + 1e-9 for i in JOINT_IDS)
        print(f"  {n}. {q_text(sol)} | FK lệch {dp:.1e} mm, {dr:.1e}° | "
              + ("trong giới hạn khớp" if inside else "NGOÀI giới hạn khớp"))
    return {"params": P, "info": info}

RAIL_TEXT = {"free": "tự do", "arm_first": "ưu tiên tay máy", "locked": "khoá ray"}

def print_trace(kin, tr):
    lo, hi = tr["lo"][0] * PRISMATIC_SCALE, tr["hi"][0] * PRISMATIC_SCALE
    print("  Xuất phát:", q_text(kin.to_joint(tr["x0"])), f"| ray được chạy trong [{lo:.1f}, {hi:.1f}] mm")
    lam_min, lam_max, eps = IK_DAMPING
    print(f"  Giảm chấn: λ_min = {lam_min:g}, λ_max = {lam_max:g}, ε = {eps:g} mm"
          + (f"; trọng số hướng w_O = {ORI_WEIGHT:g} mm/rad (J_w = W·J, e_w = W·e)" if tr["rows"] == 6 else ""))
    print(f"\n  {'k':>3s} {'|e_P| mm':>10s} {'|e_O| °':>9s} {'σ_min':>9s} {'λ':>7s} {'max|Δx|':>9s} {'co bước':>8s}  null")
    for r in tr["iters"]:
        if r["done"]:
            print(f"  {r['k']:3d} {r['pos_err']:10.4f} {math.degrees(r['rot_err']):9.4f}   -> đạt sai số cho phép, dừng")
            break
        if r["stop"]:
            why = "hết số vòng" if r["stop"] == "max_iter" else f"sai số không giảm sau {STALL_ITERS} vòng"
            print(f"  {r['k']:3d} {r['pos_err']:10.4f} {math.degrees(r['rot_err']):9.4f}   -> {why}, dừng")
            break
        raw = np.max(np.abs(r["dx_dls"] + (r["dx_null"] if r["dx_null"] is not None else 0)))
        print(f"  {r['k']:3d} {r['pos_err']:10.4f} {math.degrees(r['rot_err']):9.4f} {r['sv'][-1]:9.3f} "
              f"{math.sqrt(r['lam2']):7.3f} {raw:9.4f} {min(1.0, 1 / r['scale']) if r['scale'] > 0 else 1:8.4f}  "
              + ("có" if r["dx_null"] is not None else "-"))
    print("\n  Kết quả:", "THÀNH CÔNG" if tr["ok"] else "CHƯA HỘI TỤ (phần mềm sẽ thử lại từ điểm xuất phát khác)")
    print("  q =", q_text(tr["q"]))
    print(f"  sai số vị trí {tr['pos_err']:.4f} mm, sai số hướng {tr['rot_err_deg']:.4f}°")

def print_ik(kin, target_pos, target_rot, q_init, rail_mode="free", rail_travel=0.0):
    kin.set_rail_options(rail_mode, rail_travel)
    rc = reach_check(kin, target_pos)
    print("ĐỘNG HỌC NGƯỢC – đích", vec(target_pos), "mm" + ("" if target_rot is None else " + hướng"),
          f"| ray GX: {RAIL_TEXT[kin.rail_mode]}" + (f", quãng tối đa {rail_travel:g} mm" if rail_travel > 0 else ""))
    print(f"  Kiểm tra tầm với: đoạn gốc J1 từ {vec(rc['a'])} tới {vec(rc['b'])}, điểm gần nhất {vec(rc['closest'])}")
    print(f"  khoảng cách {rc['dist']:.3f} mm − tầm với {rc['reach']:.3f} mm = {rc['gap']:.3f} mm "
          + ("-> NGOÀI TẦM VỚI" if rc["gap"] > 0 else "-> trong tầm với"))
    gap = kin.reach_gap(target_pos, q_init or {i: 0.0 for i in JOINT_IDS})
    if abs(gap - rc["gap"]) > 1e-9:
        print(f"  Với giới hạn ray của tuỳ chọn này: g = {gap:.3f} mm " + ("-> NGOÀI TẦM VỚI" if gap > 0 else "-> trong tầm với"))
    if gap > 0:
        return {"reach": rc, "gap": gap, "trace": None}
    stages = [("locked", "Bước 1 – giữ ray đứng yên, chỉ giải 6 khớp quay"),
              ("free", "Bước 2 – tay máy không tự với tới, cho ray chạy")] if kin.rail_mode == "arm_first" else [(kin.rail_mode, None)]
    traces = []
    for mode, title in stages:
        if title:
            print("\n" + title)
        tr = ik_trace(kin, target_pos, target_rot, q_init, rail_mode=mode)
        print_trace(kin, tr)
        traces.append(tr)
        if tr["ok"]:
            break
    return {"reach": rc, "gap": gap, "trace": traces[-1], "stages": traces}

def to_jsonable(obj):
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    if isinstance(obj, dict):
        return {str(k): to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_jsonable(v) for v in obj]
    return obj

def parse_q(values):
    if len(values) != 7:
        raise SystemExit("Cần đủ 7 giá trị: GX (mm) J1 J2 J3 J4 J5 J6 (°)")
    return {i: float(v) for i, v in zip(JOINT_IDS, values)}

def main():
    ap = argparse.ArgumentParser(description="Tính động học thuận / ngược từng bước")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p_fk = sub.add_parser("fk", help="Động học thuận + Jacobian")
    p_fk.add_argument("q", nargs=7, type=float, metavar="Q", help="GX (mm) J1 … J6 (°)")
    p_fk.add_argument("--poe", action="store_true", help="Thêm động học thuận theo PoE và phương trình gốc dạng đóng")
    p_ik = sub.add_parser("ik", help="Động học ngược")
    p_ik.add_argument("xyz", nargs=3, type=float, metavar="P", help="X Y Z (mm)")
    p_ik.add_argument("--rpy", nargs=3, type=float, metavar="A", help="RX RY RZ (°) nếu cần cả hướng")
    p_ik.add_argument("--start", nargs=7, type=float, metavar="Q", help="Tư thế xuất phát (mặc định: mọi khớp = 0)")
    p_ik.add_argument("--rail", choices=("free", "arm_first", "locked"), default="free",
                      help="Ray GX khi giải: free = tự do, arm_first = ưu tiên tay máy, locked = khoá ray")
    p_ik.add_argument("--travel", type=float, default=0.0, help="Quãng ray tối đa mỗi lần giải (mm), 0 = không giới hạn")
    p_ika = sub.add_parser("ika", help="Động học ngược giải tích khi cố định ray GX (mọi nghiệm)")
    p_ika.add_argument("xyz", nargs="*", type=float, metavar="P", help="X Y Z (mm) của TCP")
    p_ika.add_argument("--rpy", nargs=3, type=float, metavar="A", help="RX RY RZ (°) của TCP")
    p_ika.add_argument("--gx", type=float, help="Vị trí ray GX cố định (mm)")
    p_ika.add_argument("--pose", nargs=7, type=float, metavar="Q", help="Lấy đích là TCP của tư thế này (GX J1 … J6)")
    for p in (p_fk, p_ik, p_ika):
        p.add_argument("--json", help="Lưu toàn bộ số liệu ra file JSON")
    args = ap.parse_args()

    np.set_printoptions(suppress=True)
    kin = RobotKinematics()
    if args.cmd == "fk":
        data = print_fk(kin, parse_q(args.q))
        if args.poe:
            T_dh = np.eye(4); T_dh[:3, :3], T_dh[:3, 3] = data["R_E"], data["p_E"]
            data["poe"] = print_poe(kin, parse_q(args.q), T_dh)
    elif args.cmd == "ika":
        if args.pose:
            pose = parse_q(args.pose)
            T, g = kin.tcp_pose(pose), pose[2] if args.gx is None else args.gx
        elif len(args.xyz) == 3 and args.rpy and args.gx is not None:
            T = np.eye(4); T[:3, :3], T[:3, 3] = rpy_to_matrix(*args.rpy), args.xyz
            g = args.gx
        else:
            raise SystemExit("Cần X Y Z --rpy RX RY RZ --gx G, hoặc --pose GX J1 … J6")
        data = print_ika(kin, T, g)
    else:
        rot = None if args.rpy is None else rpy_to_matrix(*args.rpy)
        start = parse_q(args.start) if args.start else None
        data = print_ik(kin, args.xyz, rot, start, args.rail, args.travel)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(to_jsonable(data), f, ensure_ascii=False, indent=1)
        print("\nĐã lưu số liệu:", args.json)

if __name__ == "__main__":
    main()
