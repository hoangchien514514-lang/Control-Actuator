#!/usr/bin/env python3
"""
LẬP BẢNG DENAVIT–HARTENBERG từ mô hình CAD (config/robot_config.xml) và ghi ra config/dh_table.xml
Phần mềm tính động học thuận theo config/dh_table.xml. Đổi gốc khâu / trục khớp / tên khâu trong robot_config.xml thì
lần mở phần mềm sau tự lập lại bảng (control_robot.sync_dh_table); công cụ này dùng để lập ngay mà không cần mở phần mềm.

  python tools/make_dh_table.py              # ghi config/dh_table.xml
  python tools/make_dh_table.py --out a.xml  # ghi ra file khác
  python tools/make_dh_table.py --check      # chỉ so config/dh_table.xml hiện có với mô hình CAD, không ghi
  python tools/make_dh_table.py --stl        # chỉ đo trục 6 khớp quay trên file STL để đối chiếu, không ghi file nào

Đối chiếu khớp quay với STL (--stl): trục của khớp i được ước lượng là trục chung của các mặt trụ đồng trục quanh khớp
trên lưới STL (khớp đường tròn qua các đỉnh lưới). Ghép các khâu đồng trục từ khâu cha xuống khâu con:
  trục khớp i = vị trí đặt khâu cha + tâm trục đo trên khâu cha (2 toạ độ vuông góc trục; toạ độ dọc trục giữ nguyên)
  vị trí khâu i đồng trục = trục khớp i − tâm trục đo trên khâu con
Kết quả chỉ để tham khảo: robot_config.xml luôn giữ đúng số do người dùng nhập từ CAD, công cụ không sửa file này.
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from kinematics.robot_model import (load_robot_config, load_dh_table, DH_TABLE_FILE, ROBOT_CONFIG_FILE,   # noqa: E402
                                    STL_DIR)
from kinematics.control_robot import (RobotKinematics, JOINT_IDS, DH_TOL_MM, DH_TOL_DEG,   # noqa: E402
                                      AXIS_INDEX, DH_JOINT_NAMES as NAMES, cad_dh_table, dh_pose_attrs, dh_table_xml,
                                      robot_config_hash)

# Nhận một mặt trụ quanh trục khớp khi: đỉnh lưới lệch đường tròn khớp được ≤ CYL_RMS (mặt trụ thật, không phải mặt
# cong khác / lỗ bu lông), phủ cung ≥ CYL_COVER, diện tích ≥ CYL_AREA; tâm cách gốc khớp khai báo ≤ CYL_SEARCH;
# chỉ xét bán kính tới CYL_RMAX (cỡ vỏ động cơ)
CYL_RMS = 0.03          # mm
CYL_COVER = 120         # °
CYL_AREA = 50.0         # mm²
CYL_SEARCH = 1.5        # mm
CYL_RMAX = 60.0         # mm
CYL_AGREE = 0.02        # mm: các mặt trụ đồng trục có tâm cách nhau không quá mức này
def print_table(table):
    print(f"  {'khớp':>4s} {'theta (°)':>11s} {'d (mm)':>10s} {'a (mm)':>10s} {'alpha (°)':>10s}")
    for k, (th, d, a, al) in enumerate(table):
        print(f"  {NAMES[k]:>4s} {math.degrees(th):11.4f} {d:10.4f} {a:10.4f} {math.degrees(al):10.4f}")

# ---------------------------------------------------------
# HIỆU CHUẨN KHỚP QUAY TỪ FILE STL
# ---------------------------------------------------------
def read_stl(name):
    """Tam giác của file STL khâu (n x 3 x 3, mm, hệ toạ độ của file): định dạng nhị phân đọc thẳng, ASCII đọc dòng vertex"""
    for ext in (".STL", ".stl"):
        path = os.path.join(ROOT, STL_DIR, name + ext)
        if os.path.isfile(path):
            break
    else:
        sys.exit(f"Không thấy file {STL_DIR}/{name}.STL")
    with open(path, "rb") as f:
        data = f.read()
    n = int.from_bytes(data[80:84], "little") if len(data) >= 84 else -1
    if len(data) == 84 + 50 * n:
        rec = np.frombuffer(data, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
        return rec["v"].astype(float)
    pts = [ln.split()[1:4] for ln in data.decode("ascii", "ignore").splitlines() if ln.strip().startswith("vertex")]
    return np.array(pts, dtype=float).reshape(-1, 3, 3)

def fit_circle(P):
    """Đường tròn qua các điểm 2D (bình phương tối thiểu đại số): tâm, bán kính, độ lệch rms của điểm"""
    cx, cy, k = np.linalg.lstsq(np.c_[2 * P, np.ones(len(P))], (P ** 2).sum(1), rcond=None)[0]
    c = np.array([cx, cy])
    r = math.sqrt(max(k + c @ c, 0.0))
    return c, r, float(np.sqrt(np.mean((np.linalg.norm(P - c, axis=1) - r) ** 2)))

def stl_axis(tri, ax, guess):
    """
    Tâm trục khớp (2 toạ độ vuông góc trục ax, hệ của file STL) từ các mặt trụ đồng trục quanh guess:
    lấy các mặt tam giác song song trục có pháp tuyến đi qua gần tâm, gom theo bán kính, khớp đường tròn qua đỉnh.
    Trả về (tâm, [(bán kính, tâm, rms, diện tích)]); không thấy mặt trụ nào -> (None, [])
    """
    o = [k for k in range(3) if k != ax]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(nrm, axis=1)
    ok = area > 1e-9
    tri, nrm, area = tri[ok], nrm[ok] / (2 * area[ok, None]), area[ok]
    side = np.abs(nrm[:, ax]) < 0.02                       # Mặt bên của trụ: song song trục khớp
    tri, nrm, area = tri[side], nrm[side][:, o], area[side]
    nrm /= np.linalg.norm(nrm, axis=1)[:, None]
    mid = tri.mean(axis=1)[:, o]
    guess = np.asarray(guess, dtype=float)
    center, found = guess, []
    for _ in range(2):                                     # Lần 2 gom lại quanh tâm vừa đo
        d = mid - center
        r = np.linalg.norm(d, axis=1)
        keep = (np.abs(d[:, 0] * nrm[:, 1] - d[:, 1] * nrm[:, 0]) < CYL_SEARCH) & (r > 1.0) & (r < CYL_RMAX)
        cands = []
        for b in np.unique(np.round(r[keep] * 2) / 2):
            g = keep & (np.abs(r - b) <= 0.5)
            P = np.unique(np.round(tri[g][:, :, o].reshape(-1, 2), 4), axis=0)
            if len(P) < 8 or area[g].sum() < CYL_AREA:
                continue
            c, rad, rms = fit_circle(P)
            ang = np.degrees(np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0]))
            cover = 10 * len(np.unique(np.floor(ang / 10)))
            if rms <= CYL_RMS and cover >= CYL_COVER and np.linalg.norm(c - guess) <= CYL_SEARCH:
                cands.append((rad, c, rms, float(area[g].sum())))
        cyls = []
        for cyl in sorted(cands, key=cyl_weight, reverse=True):   # Hai nhóm bán kính kề nhau cùng 1 mặt trụ -> giữ 1
            if all(abs(cyl[0] - f[0]) > 0.3 for f in cyls):
                cyls.append(cyl)
        if not cyls:
            return None, []
        # Mặt trụ đồng trục có tâm trùng nhau: gom các tâm cách nhau ≤ CYL_AGREE, lấy nhóm tin cậy nhất (mặt trụ khác
        # trục nằm gần, vd. nửa trụ lệch tâm, tách ra nhóm riêng)
        w = np.array([cyl_weight(c) for c in cyls])
        C = np.array([c[1] for c in cyls])
        best = max((np.linalg.norm(C - c, axis=1) <= CYL_AGREE for c in C), key=lambda m: w[m].sum())
        center = (C[best] * w[best, None]).sum(0) / w[best].sum()
        found = [c for c, b in zip(cyls, best) if b]
    return center, found

def cyl_weight(cyl):
    """Độ tin cậy của mặt trụ (bán kính, tâm, rms, diện tích): càng tròn đều (mặt trụ thật trong CAD có rms ≈ 0),
    càng rộng càng tin cậy"""
    return cyl[3] / (cyl[2] + 0.001) ** 2

def read_positions(path):
    """{id khâu: AbsolutePosition (mm)} đọc thẳng từ robot_config.xml"""
    pos = {}
    for node in ET.parse(path).getroot().iter("Link"):
        p = node.find("AbsolutePosition")
        pos[int(node.get("id"))] = np.array([float(p.get(k, 0)) for k in "xyz"])
    return pos

def measure_stl(path):
    """
    Đo trục 6 khớp quay trên file STL và ghép các khâu đồng trục (xem đầu file); chỉ đọc, không ghi file.
    Trả về các dòng báo cáo [(khớp, trục, gốc khớp trong robot_config.xml, trục đo trên STL, số mặt trụ cha / con)]
    """
    _, axes, names, _ = load_robot_config()
    pos = read_positions(path)
    place = {2: pos[2].copy()}         # Vị trí đặt file STL đồng trục; bàn trượt GX (khâu cha của J1) giữ nguyên
    rows = []
    for k, i in enumerate(JOINT_IDS[1:], start=1):
        ax = AXIS_INDEX[axes.get(i, "z")]
        o = [j for j in range(3) if j != ax]
        rel = pos[i] - pos[i - 1]      # Gốc khớp i trong hệ file STL khâu cha (theo robot_config.xml)
        c_par, f_par = stl_axis(read_stl(names[i - 1]), ax, rel[o])
        c_ch, f_ch = stl_axis(read_stl(names[i]), ax, np.zeros(2))
        P = place[i - 1] + rel
        if c_par is not None:
            P[o] = place[i - 1][o] + c_par
        place[i] = P.copy()
        if c_ch is not None:
            place[i][o] -= c_ch
        rows.append((NAMES[k], axes.get(i, "z"), pos[i], P, len(f_par), len(f_ch)))
    return rows

def print_stl_report(rows):
    print(f"  {'khớp':>4s} {'trục':>4s}  {'gốc khớp trong robot_config.xml (mm)':>36s}  {'trục đo trên STL (mm)':>30s}  "
          f"{'lệch':>6s}  mặt trụ cha/con")
    worst = 0.0
    for name, axis, old, new, n_par, n_ch in rows:
        d = float(np.linalg.norm(new - old))
        worst = max(worst, d)
        print(f"  {name:>4s} {axis:>4s}  " + " ".join(f"{v:11.3f}" for v in old) + "  "
              + " ".join(f"{v:9.3f}" for v in new) + f"  {d:6.3f}  {n_par}/{n_ch}")
        if n_par == 0 or n_ch == 0:
            print(f"        {name}: không thấy mặt trụ quanh trục ở khâu {'cha' if n_par == 0 else 'con'}")
    print(f"  Lệch lớn nhất: {worst:.3f} mm (chỉ để tham khảo, robot_config.xml không bị sửa)")
    return worst

def check():
    """So config/dh_table.xml với robot_config.xml, không ghi file. True nếu bảng trong file khớp mô hình CAD"""
    kin = RobotKinematics()
    if kin.dh_error:
        sys.exit(f"Không đọc được {DH_TABLE_FILE}: {kin.dh_error} – mở phần mềm hoặc chạy python tools/make_dh_table.py "
                 "để lập lại")
    if kin.dh_file_mismatch is None:
        sys.exit(f"Chưa có {DH_TABLE_FILE} – mở phần mềm hoặc chạy python tools/make_dh_table.py để lập")
    mm, deg = kin.dh_file_mismatch
    ok = mm <= DH_TOL_MM and deg <= DH_TOL_DEG
    if ok:
        state = "KHỚP"
    elif kin.dh_stale:
        state = ("CŨ – robot_config.xml đã đổi sau lần lập bảng; lần mở phần mềm sau tự lập lại "
                 "(hoặc chạy python tools/make_dh_table.py)")
    else:
        state = f"LỆCH quá {DH_TOL_MM} mm / {DH_TOL_DEG}° – bảng đã sửa tay (source_hash trùng cấu hình), phần mềm giữ nguyên"
    print(f"{DH_TABLE_FILE}: lệch mô hình CAD {mm:.6f} mm, {deg:.6f}° -> {state}")
    if ok and (load_dh_table() or {}).get("source_hash") != kin.config_hash:
        print("  Chưa ghi dấu source_hash của robot_config.xml hiện tại – phần mềm tự ghi khi mở")
    return ok

def main():
    ap = argparse.ArgumentParser(description="Lập bảng DH từ config/robot_config.xml")
    ap.add_argument("--out", default=os.path.join(ROOT, DH_TABLE_FILE), help="File XML ghi ra")
    ap.add_argument("--check", action="store_true", help="Chỉ kiểm tra bảng DH hiện có với mô hình CAD")
    ap.add_argument("--stl", action="store_true",
                    help="Chỉ đo trục khớp quay trên file STL để đối chiếu với robot_config.xml (không ghi file)")
    args = ap.parse_args()
    if args.check:
        sys.exit(0 if check() else 1)
    if args.stl:
        print("Trục khớp quay đo trên file STL (tư thế 0, hệ gốc):")
        print_stl_report(measure_stl(os.path.join(ROOT, ROBOT_CONFIG_FILE)))
        return

    t, axes, link_names, _ = load_robot_config()
    table, T_base, T_tool = cad_dh_table(t, {i: axes.get(i, 'z') for i in JOINT_IDS})
    with open(args.out, "w", encoding="utf-8", newline="\n") as f:
        f.write(dh_table_xml(table, T_base, T_tool, link_names, robot_config_hash(t, axes, link_names)))
    # Đọc lại file vừa ghi: số làm tròn 6 chữ số vẫn phải khớp bảng tính được
    back = load_dh_table(args.out)
    err = max(max(abs(math.radians(r[0]) - th), abs(r[1] - d), abs(r[2] - a), abs(math.radians(r[3]) - al))
              for r, (th, d, a, al) in zip((back["joints"][i] for i in JOINT_IDS), table))
    assert err < 1e-5, f"bảng ghi ra lệch {err}"
    print("Đã ghi", args.out)
    print_table(table)
    np.set_printoptions(precision=4, suppress=True)
    print("  Base:", dh_pose_attrs(T_base))
    print("  Tool:", dh_pose_attrs(T_tool))
    if os.path.abspath(args.out) == os.path.abspath(os.path.join(ROOT, DH_TABLE_FILE)):
        check()

if __name__ == "__main__":
    main()
