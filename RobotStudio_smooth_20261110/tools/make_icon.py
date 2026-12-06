import os
from PIL import Image

# Tạo biểu tượng phần mềm assets/logo.ico từ ảnh assets/Logo.png (chạy: python tools/make_icon.py)
ASSETS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets")

img = Image.open(os.path.join(ASSETS, "Logo.png"))
img.save(os.path.join(ASSETS, "logo.ico"), format="ICO", sizes=[(256, 256)])
