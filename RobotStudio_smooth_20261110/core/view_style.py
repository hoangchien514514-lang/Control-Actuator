from PyQt5.QtCore import QObject, QSettings, pyqtSignal
from PyQt5.QtGui import QColor
from core.theme import color, readable_text

# ==========================================
# MÀU MÔ HÌNH 3D VÀ NỀN KHUNG 3D (trang Setting, tab Chung) – dùng chung cho khung 3D ở Home, Move, Program
#   - Màu từng khâu: 1 = ray (đế), 2 = bàn trượt GX, 3 … 8 = khâu J1 … J6
#   - Nền: theo giao diện (sáng / tối, màu view_bg của theme) | một màu | chuyển màu từ trên xuống dưới
#   - Lưu trong QSettings (view3d/*), đổi -> phát changed, các khung 3D áp dụng ngay
#   - Khâu va chạm (đỏ) và khâu đang hiệu chỉnh mốc 0 (xanh lá) vẫn được tô đè lên màu đã chọn (ui/view3d.py)
# ==========================================

DEFAULT_LINK_COLORS = {1: "#CFD8DC", 2: "#90A4AE", 3: "#BA68C8", 4: "#00BCD4", 5: "#FF9800", 6: "#FFEB3B",
                       7: "#2196F3", 8: "#ECEFF1"}
BACKGROUND_MODES = ("theme", "solid", "gradient")
DEFAULT_BG_MODE = "theme"
DEFAULT_BG_COLOR = "#F2F5F8"    # Một màu; với chuyển màu là màu ở đáy khung
DEFAULT_BG_TOP = "#9FB4CC"      # Màu ở đỉnh khung khi chuyển màu


def _valid(value, default):
    c = QColor(value)
    return c.name().upper() if value and c.isValid() else default


class ViewStyle(QObject):
    changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.settings = QSettings("TruongXuanDu", "RobotStudio")
        saved = self.settings.value("view3d/link_colors", "", type=str).split(",")
        self.link_colors = {i: _valid(saved[i - 1] if i - 1 < len(saved) else "", c)
                            for i, c in DEFAULT_LINK_COLORS.items()}
        mode = self.settings.value("view3d/bg_mode", DEFAULT_BG_MODE, type=str)
        self.bg_mode = mode if mode in BACKGROUND_MODES else DEFAULT_BG_MODE
        self.bg_color = _valid(self.settings.value("view3d/bg_color", DEFAULT_BG_COLOR, type=str), DEFAULT_BG_COLOR)
        self.bg_top = _valid(self.settings.value("view3d/bg_top", DEFAULT_BG_TOP, type=str), DEFAULT_BG_TOP)

    # ---------------- đọc ----------------
    def link_color(self, i):
        return self.link_colors.get(i, "#FFFFFF")

    def background(self):
        """(màu đáy, màu đỉnh hoặc None nếu một màu) đang áp dụng cho khung 3D"""
        if self.bg_mode == "solid":
            return self.bg_color, None
        if self.bg_mode == "gradient":
            return self.bg_color, self.bg_top
        return color("view_bg"), None

    def axes_text(self):
        """Màu chữ X / Y / Z của hệ trục ở góc dưới khung 3D: đọc rõ trên màu nền ở đáy"""
        if self.bg_mode == "theme":
            return color("axes_text")
        return readable_text(self.bg_color)

    def is_default_links(self):
        return self.link_colors == DEFAULT_LINK_COLORS

    def is_default_background(self):
        return (self.bg_mode, self.bg_color, self.bg_top) == (DEFAULT_BG_MODE, DEFAULT_BG_COLOR, DEFAULT_BG_TOP)

    # ---------------- đổi ----------------
    def _save_links(self):
        self.settings.setValue("view3d/link_colors", ",".join(self.link_colors[i] for i in sorted(self.link_colors)))

    def set_link_color(self, i, value):
        value = _valid(value, None)
        if value is None or i not in self.link_colors or self.link_colors[i] == value:
            return False
        self.link_colors[i] = value
        self._save_links()
        self.changed.emit()
        return True

    def reset_link_colors(self):
        if self.is_default_links():
            return False
        self.link_colors = dict(DEFAULT_LINK_COLORS)
        self._save_links()
        self.changed.emit()
        return True

    def set_background(self, mode=None, bg_color=None, top=None):
        """Đổi kiểu nền và / hoặc màu nền (màu đáy) / màu đỉnh; giá trị None = giữ nguyên"""
        new = (mode if mode in BACKGROUND_MODES else self.bg_mode, _valid(bg_color, self.bg_color),
               _valid(top, self.bg_top))
        if new == (self.bg_mode, self.bg_color, self.bg_top):
            return False
        self.bg_mode, self.bg_color, self.bg_top = new
        self.settings.setValue("view3d/bg_mode", self.bg_mode)
        self.settings.setValue("view3d/bg_color", self.bg_color)
        self.settings.setValue("view3d/bg_top", self.bg_top)
        self.changed.emit()
        return True

    def reset_background(self):
        return self.set_background(DEFAULT_BG_MODE, DEFAULT_BG_COLOR, DEFAULT_BG_TOP)


_style = None


def view_style():
    global _style
    if _style is None:
        _style = ViewStyle()
    return _style
