import os
import subprocess
import sys
import time
import zipfile
import xml.etree.ElementTree as ET

# Đóng gói bản gửi cho người khác (chạy: python tools/build_release.py)
#   1. Kiểm tra mọi khâu khai báo trong config/robot_config.xml đều có file STL trong assets/STL, và bảng DH
#      config/dh_table.xml khớp mô hình CAD (robot_config.xml đã đổi -> tự lập lại bảng DH như khi mở phần mềm)
#   2. Build lại bằng PyInstaller theo Robot_Simulation.spec
#   3. Kiểm tra bản build có đủ tài nguyên (ngôn ngữ, theme, cấu hình, và file STL của từng khâu – tên khâu đọc từ
#      config/robot_config.xml, nên đổi mô hình / đổi tên file STL thì chỉ cần sửa file config)
#   4. Nén cả thư mục dist/Robot_Simulation thành release/Robot_Simulation_<ngày>.zip
# Người nhận chỉ cần giải nén rồi mở Robot_Simulation\Robot_Simulation.exe, không cần cài Python.
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
APP_DIR = os.path.join(ROOT, "dist", "Robot_Simulation")
REQUIRED = [
    "Robot_Simulation.exe",
    "_internal/assets/lang/vi.json",
    "_internal/assets/lang/en.json",
    "_internal/assets/themes/style.qss",
    "_internal/assets/themes/light.json",
    "_internal/assets/themes/dark.json",
    "_internal/assets/logo.ico",
    "_internal/config/robot_config.xml",
    "_internal/config/dh_table.xml",
    "_internal/config/motor_config.json",
]


def link_names():
    """Tên file STL của các khâu (thuộc tính name của <Link>) trong config/robot_config.xml"""
    root = ET.parse(os.path.join(ROOT, "config", "robot_config.xml")).getroot()
    return [link.get("name") for link in root.iter("Link") if link.get("name")]


def missing_stl(stl_dir):
    """Khâu nào chưa có file <tên>.STL / .stl (không phân biệt hoa thường, như Windows khi phần mềm mở file)"""
    files = {f.lower() for f in os.listdir(stl_dir)} if os.path.isdir(stl_dir) else set()
    return [n for n in link_names() if f"{n}.stl".lower() not in files]


def check_source():
    print("[1/4] Kiểm tra file STL theo config/robot_config.xml: " + ", ".join(link_names()))
    missing = missing_stl(os.path.join(ROOT, "assets", "STL"))
    if missing:
        sys.exit("config/robot_config.xml khai báo khâu chưa có file STL trong assets/STL: " + ", ".join(missing))
    # Bảng DH (động học thuận) phải đi theo robot_config.xml: chưa có / đọc lỗi / robot_config.xml đã đổi -> lập lại
    # (như khi mở phần mềm); bảng sửa tay lệch mô hình CAD -> dừng, vì robot 3D / TCP của bản build sẽ sai
    sys.path.insert(0, ROOT)
    from kinematics.control_robot import RobotKinematics, sync_dh_table
    sync = sync_dh_table()
    if sync["action"] == "write_failed":
        sys.exit(f"Không ghi được config/dh_table.xml: {sync['error']}")
    if sync["action"] in ("created", "rebuilt", "updated"):
        print(f"      config/dh_table.xml đã lập lại theo robot_config.xml ({sync['action']}"
              + (f", bản cũ: {sync['backup']}" if sync["backup"] else "") + ")")
    kin = RobotKinematics()
    if kin.dh_source != "file" or not kin.dh_matches_cad:
        sys.exit("config/dh_table.xml đã sửa tay và lệch config/robot_config.xml quá "
                 f"{kin.dh_mismatch[0]:.3f} mm / {kin.dh_mismatch[1]:.3f}°. Xoá file (phần mềm tự lập lại) hoặc sửa lại bảng.")


def check_not_locked():
    """PyInstaller phải xoá bản build cũ trong dist/: phần mềm đang mở (hoặc thư mục đang mở trong Explorer) làm file
    bị khoá -> lỗi PermissionError giữa chừng. Thử đổi tên thư mục để phát hiện sớm"""
    if not os.path.isdir(APP_DIR):
        return
    probe = APP_DIR + "_kiem_tra_khoa"
    try:
        os.rename(APP_DIR, probe)
        os.rename(probe, APP_DIR)
    except OSError:
        sys.exit("Thư mục dist/Robot_Simulation đang bị khoá: hãy ĐÓNG phần mềm Robot_Simulation.exe đang chạy (và cửa "
                 "sổ Explorer đang mở thư mục dist), rồi chạy lại lệnh build.")


def build():
    check_not_locked()
    print("[2/4] Đang build bằng PyInstaller (vài phút)...")
    cmd = [sys.executable, "-m", "PyInstaller", "Robot_Simulation.spec", "--noconfirm", "--clean"]
    if subprocess.call(cmd, cwd=ROOT) != 0:
        sys.exit("Build lỗi. Kiểm tra đã cài đủ thư viện: pip install -r requirements.txt pyinstaller")


def check():
    print("[3/4] Kiểm tra tài nguyên trong bản build...")
    missing = [f for f in REQUIRED if not os.path.isfile(os.path.join(APP_DIR, f))]
    stl_dir = os.path.join(APP_DIR, "_internal", "assets", "STL")
    missing += [f"_internal/assets/STL/{n}.STL" for n in missing_stl(stl_dir)]
    if missing:
        sys.exit("Bản build thiếu:\n  " + "\n  ".join(missing))


def pack():
    out_dir = os.path.join(ROOT, "release")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f"Robot_Simulation_{time.strftime('%Y%m%d')}.zip")
    print(f"[4/4] Đang nén {out} ...")
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for folder, _, files in os.walk(APP_DIR):
            for name in files:
                if name.startswith("robot_log_"):      # Bỏ file log của máy build
                    continue
                path = os.path.join(folder, name)
                z.write(path, os.path.relpath(path, os.path.dirname(APP_DIR)))
    print(f"Xong: {out} ({os.path.getsize(out) / 1e6:.0f} MB)")
    print("Gửi file .zip này. Người nhận giải nén rồi mở Robot_Simulation\\Robot_Simulation.exe")


if __name__ == "__main__":
    check_source()
    if "--no-build" not in sys.argv:
        build()
    check()
    pack()
