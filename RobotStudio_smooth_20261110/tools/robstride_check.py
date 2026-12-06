#!/usr/bin/env python3
"""
KIỂM TRA 7 ĐỘNG CƠ ROBSTRIDE TRƯỚC KHI CHẠY "ROBOT THẬT" (xem docs/robstride_7_motor.md)
Công cụ CHỈ ĐỌC encoder, KHÔNG bật lực động cơ (riêng --set-id gửi lệnh đổi CAN ID).
Tắt phần mềm Robot Studio trước khi chạy (2 chương trình không dùng chung được 1 cổng COM).

  python tools/robstride_check.py --port COM5 --scan            # Động cơ nào đang trả lời, ở CAN ID nào
  python tools/robstride_check.py --port COM5 --read            # Bảng encoder -> giá trị khớp GX, J1..J6 (Ctrl+C để thoát)
  python tools/robstride_check.py --port COM5 --set-zero        # Robot đang ở tư thế 0 -> ghi zero_deg vào config/motor_config.json
  python tools/robstride_check.py --port COM5 --set-id 1 3      # Đổi CAN ID 1 -> 3 (CHỈ cắm 1 động cơ trên bus)
"""
import argparse
import math
import os
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from hardware.robstride_driver_v0 import RobStrideDriver, PROFILE_RS00, PROFILE_EL05   # noqa: E402
from hardware.motor_config import load_motor_config, save_zero_offsets, MotorConfigError, CONFIG_FILE   # noqa: E402
from hardware.robot_link import _pyserial_factory   # noqa: E402

PROFILES = {"RS00": PROFILE_RS00, "EL05": PROFILE_EL05}
CONFIG_PATH = os.path.join(ROOT, CONFIG_FILE)
# Giới hạn khớp đọc thẳng từ config/robot_config.xml (không cần mở giao diện Qt)
import xml.etree.ElementTree as ET   # noqa: E402

def joint_limits():
    root = ET.parse(os.path.join(ROOT, "config", "robot_config.xml")).getroot()
    out = {}
    for i in range(2, 9):
        node = root.find(f".//Link[@id='{i}']")
        out[i] = (float(node.get("min")), float(node.get("max")))
    return out

class Bus:
    """1 cổng COM dùng chung cho mọi động cơ (giống cách robot_link mở cổng)"""
    def __init__(self, port, baud):
        self.ser = _pyserial_factory(port, baud)
        self.lock = threading.Lock()
        self.ser.write(b"AT+AT\r\n")
        self.ser.flush()
        time.sleep(0.05)

    def driver(self, can_id, profile="RS00"):
        return RobStrideDriver(port=None, profile=PROFILES[profile], motor_id=can_id,
                               _shared_ser=self.ser, _shared_lock=self.lock)

    def read_deg(self, drv, retries=3):
        for _ in range(retries):
            p = drv.read_position_rad()
            if p is not None and math.isfinite(p):
                return math.degrees(p)
        return None

    def close(self):
        self.ser.close()

def cmd_scan(bus, ids):
    print(f"Quét CAN ID {ids[0]}..{ids[-1]} ...")
    found = []
    for cid in ids:
        deg = bus.read_deg(bus.driver(cid), retries=2)
        if deg is not None:
            found.append(cid)
            print(f"  [+] CAN ID {cid:3d} trả lời, encoder = {deg:9.2f}°")
    if not found:
        print("  [-] Không động cơ nào trả lời: kiểm tra nguồn, dây CAN (CANH/CANL), điện trở 120 Ω, baud 921600.")
    return found

def read_table(bus, motors, limits):
    rows = {}
    for key, m in motors.items():
        deg = bus.read_deg(bus.driver(m.can_id, m.profile))
        rows[key] = deg
    return rows

def cmd_read(bus, motors, limits):
    print("Xoay TỪNG khớp bằng tay (động cơ đang không có lực) và xem đúng dòng nào thay đổi. Ctrl+C để thoát.\n")
    try:
        while True:
            rows = read_table(bus, motors, limits)
            lines = [f"{'Khớp':5s} {'CAN ID':>6s} {'Encoder (°)':>12s} {'Giá trị khớp':>14s}   Giới hạn"]
            for key, m in motors.items():
                deg = rows[key]
                unit = "mm" if m.prismatic else "°"
                lo, hi = limits[key]
                if deg is None:
                    lines.append(f"{m.joint:5s} {m.can_id:6d} {'KHÔNG TRẢ LỜI':>12s}")
                    continue
                v = m.to_joint(deg)
                flag = "OK" if lo <= v <= hi else "NGOÀI GIỚI HẠN"
                lines.append(f"{m.joint:5s} {m.can_id:6d} {deg:12.2f} {v:11.2f} {unit:2s}   [{lo:g}, {hi:g}] {flag}")
            print("\n".join(lines) + "\n")
            time.sleep(0.3)
    except KeyboardInterrupt:
        pass

def cmd_set_zero(bus, motors):
    rows = {key: bus.read_deg(bus.driver(m.can_id, m.profile)) for key, m in motors.items()}
    missing = [m.joint for key, m in motors.items() if rows[key] is None]
    if missing:
        print(f"[-] Không đọc được encoder của {', '.join(missing)} – không ghi gì.")
        return
    print("Robot phải đang ở TƯ THẾ 0 của mô hình 3D (mọi khớp = 0, ray GX ở đầu ray). Encoder hiện tại:")
    for key, m in motors.items():
        print(f"  {m.joint}: zero_deg {m.zero_deg:9.2f}  ->  {rows[key]:9.2f}")
    if input("Ghi các giá trị này vào config/motor_config.json? (y/n) ").strip().lower() != "y":
        print("Đã huỷ.")
        return
    save_zero_offsets(rows, path=CONFIG_PATH)
    print("[+] Đã ghi zero_deg. Chạy --read để kiểm tra: mọi khớp phải ≈ 0.")

def cmd_set_id(bus, old, new):
    print(f"Đổi CAN ID {old} -> {new}. CHỈ được cắm DUY NHẤT động cơ cần đổi trên bus (trùng ID làm loạn cả bus).")
    if bus.read_deg(bus.driver(new), retries=2) is not None:
        print(f"[-] Đã có thiết bị trả lời ở CAN ID {new} – rút bớt động cơ khác ra rồi thử lại.")
        return
    if bus.read_deg(bus.driver(old), retries=2) is None:
        print(f"[-] Không có động cơ nào trả lời ở CAN ID {old}. Dùng --scan để xem ID hiện tại.")
        return
    if input("Tiếp tục? (y/n) ").strip().lower() != "y":
        print("Đã huỷ.")
        return
    bus.driver(old).set_can_id(new)
    time.sleep(0.2)
    deg = bus.read_deg(bus.driver(new))
    print(f"[+] Động cơ đã trả lời ở CAN ID {new} (encoder {deg:.2f}°). Dán nhãn khớp lên động cơ."
          if deg is not None else f"[!] Chưa xác nhận được ở CAN ID {new} – tắt/bật nguồn động cơ rồi --scan lại.")

def main():
    ap = argparse.ArgumentParser(description="Kiểm tra 7 động cơ RobStride (chỉ đọc encoder)")
    ap.add_argument("--port", required=True, help="Cổng COM của bộ chuyển USB-CAN, ví dụ COM5")
    ap.add_argument("--baud", type=int, default=None, help="Mặc định lấy trong config/motor_config.json (921600)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--scan", action="store_true", help="Tìm CAN ID của các động cơ đang trên bus")
    g.add_argument("--read", action="store_true", help="Bảng encoder -> giá trị khớp theo config/motor_config.json")
    g.add_argument("--set-zero", action="store_true", help="Lấy encoder hiện tại làm mốc 0 cho cả 7 khớp")
    g.add_argument("--set-id", nargs=2, type=int, metavar=("OLD", "NEW"), help="Đổi CAN ID của 1 động cơ")
    ap.add_argument("--ids", default="1-20", help="Dải CAN ID khi --scan, ví dụ 1-20")
    args = ap.parse_args()

    try:
        baud, motors = load_motor_config(path=CONFIG_PATH)
    except MotorConfigError as ex:
        if not (args.scan or args.set_id):
            sys.exit(f"[-] {ex}")
        baud, motors = 921600, {}
    bus = Bus(args.port, args.baud or baud)
    try:
        if args.scan:
            lo, hi = (int(x) for x in args.ids.split("-"))
            cmd_scan(bus, list(range(lo, hi + 1)))
        elif args.read:
            cmd_read(bus, motors, joint_limits())
        elif args.set_zero:
            cmd_set_zero(bus, motors)
        else:
            cmd_set_id(bus, *args.set_id)
    finally:
        bus.close()

if __name__ == "__main__":
    main()
