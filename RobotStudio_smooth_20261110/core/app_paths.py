import os
import sys

# ==========================================
# ĐƯỜNG DẪN TÀI NGUYÊN (chạy được cả khi đóng gói PyInstaller)
#   - Chạy từ mã nguồn: gốc là thư mục dự án (thư mục cha của core/)
#   - Chạy từ file .exe: gốc là thư mục _internal của bản đóng gói (sys._MEIPASS)
#   Tài nguyên nằm trong config/ (robot_config.xml, motor_config.json) và assets/ (STL, lang, themes, logo)
# ==========================================
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def resource_path(relative_path):
    """Lấy đường dẫn tuyệt đối tới tài nguyên, không phụ thuộc thư mục đang chạy"""
    base_path = getattr(sys, '_MEIPASS', PROJECT_ROOT)
    return os.path.join(base_path, relative_path)
