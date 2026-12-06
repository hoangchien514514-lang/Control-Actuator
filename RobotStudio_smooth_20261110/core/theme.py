import os
import json
import random
import colorsys
from string import Template
from PyQt5.QtCore import QObject, QSettings, pyqtSignal
from PyQt5.QtGui import QColor, QPalette
from PyQt5.QtWidgets import QApplication, QStyleFactory
from core.app_paths import resource_path

# ==========================================
# GIAO DIỆN (THEME)
#   - assets/themes/style.qss : 1 file stylesheet mẫu dùng biến $ten_mau (vd. $accent, $card_bg)
#   - assets/themes/<id>.json : bảng màu của từng theme (light = Sáng, dark = Tối); thêm theme mới = thêm 1 file JSON
#   - Màu chủ đạo (accent) do người dùng chọn tuỳ ý / ngẫu nhiên; các sắc độ phụ (hover, viền, nền nhạt...)
#     được tính tự động từ màu chủ đạo nên mọi màu chủ đạo đều ra giao diện hài hoà
#   - Widget gắn "vai trò" bằng set_role(widget, "card") thay vì setStyleSheet màu cứng
#   - Màu tự vẽ (mũi tên, nhãn điểm 3D, màu log, nền khung 3D) lấy bằng color("ten_mau")
#   - Theme và màu chủ đạo được lưu trong QSettings (ui/theme, ui/accent), lần mở sau tự áp dụng lại
# ==========================================

DEFAULT_THEME = "light"
DEFAULT_ACCENT = "#FF8C00"
THEME_DIR = os.path.join("assets", "themes")
TEMPLATE_FILE = "style.qss"
PRESET_ACCENTS = ["#FF8C00", "#1E88E5", "#43A047", "#8E24AA", "#E53935", "#00897B", "#3949AB", "#6D4C41"]

# ---------------- tính màu ----------------
def _rgb(color):
    c = QColor(color)
    return c.red(), c.green(), c.blue()

def _hex(rgb):
    return "#{:02X}{:02X}{:02X}".format(*(max(0, min(255, round(v))) for v in rgb))

def mix(c1, c2, t):
    """Trộn 2 màu: t = 0 -> c1, t = 1 -> c2"""
    a, b = _rgb(c1), _rgb(c2)
    return _hex([a[i] + (b[i] - a[i]) * t for i in range(3)])

def luminance(color):
    """Độ sáng cảm nhận (0..1) theo chuẩn WCAG"""
    def lin(v):
        v /= 255
        return v / 12.92 if v <= 0.03928 else ((v + 0.055) / 1.055) ** 2.4
    r, g, b = _rgb(color)
    return 0.2126 * lin(r) + 0.7152 * lin(g) + 0.0722 * lin(b)

def readable_text(background):
    """Chữ trắng trên nền đậm, chữ gần đen trên nền sáng"""
    return "#FFFFFF" if luminance(background) < 0.6 else "#1A1A1A"

def repolish(widget):
    """Áp lại stylesheet sau khi đổi thuộc tính (vai trò / trạng thái) của widget"""
    widget.style().unpolish(widget)
    widget.style().polish(widget)
    widget.update()

def set_role(widget, role):
    """Gắn vai trò cho widget; style tương ứng nằm trong assets/themes/style.qss"""
    widget.setProperty("role", role)
    return widget

def set_state(widget, state):
    """Đổi trạng thái hiển thị (ok / warn / error / info) và áp lại style nếu khác trạng thái cũ"""
    if widget.property("state") != state:
        widget.setProperty("state", state)
        repolish(widget)

class ThemeManager(QObject):
    theme_changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.settings = QSettings("TruongXuanDu", "RobotStudio")
        themes = dict(self.available_themes())
        saved = self.settings.value("ui/theme", DEFAULT_THEME, type=str)
        self.theme_id = saved if saved in themes else DEFAULT_THEME
        accent = self.settings.value("ui/accent", DEFAULT_ACCENT, type=str)
        self.accent = QColor(accent).name().upper() if QColor(accent).isValid() else DEFAULT_ACCENT
        self._default_style = None      # Style Qt gốc của hệ điều hành (dùng lại cho theme Sáng)
        self._applied_style = ""        # Style Qt đang áp dụng
        self.meta, self.colors = {}, {}
        self._load()

    # ---------------- đọc theme ----------------
    @staticmethod
    def available_themes():
        """[(id, meta)] của mọi file assets/themes/*.json"""
        result = []
        folder = resource_path(THEME_DIR)
        for fname in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
            if fname.endswith(".json"):
                try:
                    with open(os.path.join(folder, fname), encoding="utf-8") as f:
                        result.append((fname[:-5], json.load(f).get("_meta", {})))
                except (OSError, ValueError):
                    continue
        result.sort(key=lambda item: item[1].get("order", 99))
        return result

    def _load(self):
        try:
            with open(resource_path(os.path.join(THEME_DIR, f"{self.theme_id}.json")), encoding="utf-8") as f:
                data = json.load(f)
        except (OSError, ValueError):
            data = {}
        self.meta = data.get("_meta", {})
        self.colors = self._compute(data.get("colors", {}))

    def _compute(self, base):
        """Bảng màu cuối cùng = màu của theme + họ màu tính từ màu chủ đạo; giá trị "@ten" tham chiếu màu khác"""
        colors = dict(base)
        surface = colors.get("card_bg", "#FFFFFF")
        text = colors.get("text", "#333333")
        a = self.accent
        colors.update({
            "accent": a,
            "on_accent": readable_text(a),
            "accent_hover": mix(a, text, 0.12),
            "accent_pressed": mix(a, text, 0.25),
            "accent_text": mix(a, text, 0.15),
            "accent_mid": mix(a, surface, 0.25),
            "accent_light": mix(a, surface, 0.5),
            "accent_border": mix(a, surface, 0.6),
            "accent_soft": mix(a, surface, 0.88),
            # Mũi tên toạ độ: nền nhạt pha màu chủ đạo, chữ màu chủ đạo đậm (theme tối pha đậm hơn để còn thấy màu)
            "arrow_bg": mix(a, surface, 0.65 if self.meta.get("dark") else 0.72),
        })
        colors["arrow_text"] = colors["accent_text"]
        for _ in range(3):      # Giải các tham chiếu "@ten" (cho phép tham chiếu lồng nhau)
            for key, value in colors.items():
                if isinstance(value, str) and value.startswith("@"):
                    colors[key] = colors.get(value[1:], value)
        return colors

    # ---------------- dùng màu ----------------
    def color(self, token, default="#FF00FF"):
        return self.colors.get(token, default)

    def qcolor(self, token):
        return QColor(self.color(token))

    def is_dark(self):
        return bool(self.meta.get("dark", False))

    def stylesheet(self):
        try:
            with open(resource_path(os.path.join(THEME_DIR, TEMPLATE_FILE)), encoding="utf-8") as f:
                template = f.read()
        except OSError:
            return ""
        return Template(template).safe_substitute(self.colors)

    def _palette(self, app):
        """Bảng màu Qt cho theme tối: các widget không có style riêng (ô chọn, hộp thoại, thanh cuộn...) cũng tối theo"""
        if not self.meta.get("palette"):
            return app.style().standardPalette()
        c = self.qcolor
        pal = QPalette()
        roles = {QPalette.Window: "window_bg", QPalette.WindowText: "text", QPalette.Base: "input_bg",
                 QPalette.AlternateBase: "panel_bg", QPalette.ToolTipBase: "card_bg", QPalette.ToolTipText: "text",
                 QPalette.Text: "text", QPalette.Button: "card_bg", QPalette.ButtonText: "text",
                 QPalette.Highlight: "accent", QPalette.HighlightedText: "on_accent", QPalette.Link: "accent",
                 QPalette.Light: "border", QPalette.Midlight: "border", QPalette.Mid: "panel_alt_bg",
                 QPalette.Dark: "window_bg", QPalette.Shadow: "window_bg"}
        for role, token in roles.items():
            pal.setColor(role, c(token))
        pal.setColor(QPalette.PlaceholderText, c("text_hint"))
        for role in (QPalette.WindowText, QPalette.Text, QPalette.ButtonText):
            pal.setColor(QPalette.Disabled, role, c("disabled_text"))
        return pal

    def apply(self, app=None):
        """Áp theme cho toàn ứng dụng rồi báo cho các trang cập nhật phần màu tự vẽ"""
        app = app or QApplication.instance()
        if app is None:
            return
        if self._default_style is None:
            # Lần áp đầu tiên (chưa có stylesheet): ghi nhớ style gốc của hệ điều hành
            self._default_style = self._applied_style = app.style().objectName()
        wanted = self.meta.get("qt_style", "default")
        wanted = self._default_style if wanted == "default" else wanted
        # Tự nhớ style đang dùng: khi đã có stylesheet, app.style() là lớp bọc nên không đọc được tên
        if wanted.lower() != self._applied_style.lower():
            style = QStyleFactory.create(wanted)
            if style is not None:
                app.setStyle(style)
                self._applied_style = wanted
        app.setPalette(self._palette(app))
        app.setStyleSheet(self.stylesheet())
        self.theme_changed.emit()

    # ---------------- đổi theme / màu ----------------
    def set_theme(self, theme_id):
        if theme_id == self.theme_id or theme_id not in dict(self.available_themes()):
            return
        self.theme_id = theme_id
        self.settings.setValue("ui/theme", theme_id)
        self._load()
        self.apply()

    def set_accent(self, color):
        color = QColor(color)
        if not color.isValid() or color.name().upper() == self.accent:
            return
        self.accent = color.name().upper()
        self.settings.setValue("ui/accent", self.accent)
        self._load()
        self.apply()

    def random_accent(self):
        """Màu chủ đạo ngẫu nhiên nhưng đủ đậm và tươi để chữ / nút vẫn dễ đọc"""
        h, s, v = random.random(), random.uniform(0.6, 0.9), random.uniform(0.72, 0.95)
        self.set_accent(_hex([x * 255 for x in colorsys.hsv_to_rgb(h, s, v)]))
        return self.accent

    def reset_accent(self):
        self.set_accent(DEFAULT_ACCENT)

_manager = None

def theme_manager():
    global _manager
    if _manager is None:
        _manager = ThemeManager()
    return _manager

def color(token, default="#FF00FF"):
    return theme_manager().color(token, default)

def qcolor(token):
    return theme_manager().qcolor(token)
