from PyQt5.QtWidgets import QAbstractButton, QWidget, QHBoxLayout
from PyQt5.QtGui import QPainter, QPainterPath, QFont, QPolygonF
from PyQt5.QtCore import Qt, QPointF, QRectF
from ui.view3d import enable_hold_repeat
from core.i18n import tr
from core.theme import qcolor, set_role

# ==========================================
# NÚT HÌNH MŨI TÊN CHO BẢNG DI CHUYỂN TỌA ĐỘ (X, Y, Z)
# Màu mũi tên tính từ màu chủ đạo của theme (arrow_bg / accent / accent_pressed)
# ==========================================

class ArrowButton(QAbstractButton):
    """
    Nút vẽ hình mũi tên, chỉ nhận chuột trong phần hình mũi tên.
    kind: 'up' | 'down' | 'left' | 'right'
    """
    def __init__(self, text, kind, parent=None):
        super().__init__(parent)
        self.setText(text)
        self.kind = kind
        self._path = QPainterPath()
        self._anchor = QPointF()
        self.setCursor(Qt.PointingHandCursor)

    def resizeEvent(self, event):
        self._build_path()
        super().resizeEvent(event)

    def _build_path(self):
        self._path, self._anchor = straight_arrow_path(self.width(), self.height(), self.kind)

    def hitButton(self, pos):
        return self._path.contains(QPointF(pos))

    def enterEvent(self, event):
        self.update(); super().enterEvent(event)

    def leaveEvent(self, event):
        self.update(); super().leaveEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        if not self.isEnabled():
            p.setOpacity(0.35)          # Bị khoá (thả động cơ, hiệu chỉnh mốc 0): vẽ mờ
        token = "accent_pressed" if self.isDown() else ("accent" if self.underMouse() else "arrow_bg")
        p.fillPath(self._path, qcolor(token))
        p.setPen(qcolor("on_accent") if token != "arrow_bg" else qcolor("arrow_text"))
        font = QFont(); font.setBold(True); font.setPointSize(9)
        p.setFont(font)
        # Căn giữa chữ quanh điểm neo (không phụ thuộc DPI / cỡ chữ hệ thống)
        box = QRectF(self._anchor.x() - 40, self._anchor.y() - 15, 80, 30)
        p.drawText(box, Qt.AlignCenter, self.text())

def straight_arrow_path(w, h, direction, m=2):
    """Mũi tên thẳng vừa khung w x h: đầu tam giác + thân chữ nhật"""
    # Dựng mũi tên hướng lên trong khung (L = dài, S = rộng) rồi xoay theo hướng
    vertical = direction in ('up', 'down')
    L, S = (h, w) if vertical else (w, h)
    head = L * 0.45
    shaft = S * 0.56
    pts = [(S / 2, m), (S - m, head), ((S + shaft) / 2, head), ((S + shaft) / 2, L - m),
           ((S - shaft) / 2, L - m), ((S - shaft) / 2, head), (m, head)]
    anchor = (S / 2, (head + L) / 2)

    def tf(x, y):
        if direction == 'up': return x, y
        if direction == 'down': return S - x, L - y
        if direction == 'left': return y, S - x
        return L - y, x  # right

    path = QPainterPath()
    path.addPolygon(QPolygonF([QPointF(*tf(x, y)) for x, y in pts]))
    path.closeSubpath()
    ax, ay = tf(*anchor)
    if direction in ('left', 'right'):
        # Chữ đặt giữa thân, không đặt trong phần đầu mũi tên
        ax = (L - head) / 2 + (head if direction == 'left' else 0)
    return path, QPointF(ax, ay)

# ==========================================
# BẢNG DI CHUYỂN: cụm tịnh tiến TCP (X, Y, Z), giữ nguyên hướng TCP
# ==========================================
# (khoá ngôn ngữ của nhãn, hình, x, y, w, h, trục, chiều)
TRANSLATE_LAYOUT = [
    ("jog.z_plus",  'up',    5,   0, 60, 75, 'z', +1),
    ("jog.z_minus", 'down', 165,  0, 60, 75, 'z', -1),
    ("jog.x_minus", 'up',    85, 50, 60, 45, 'x', -1),
    ("jog.y_minus", 'left',  10, 95, 75, 45, 'y', -1),
    ("jog.y_plus",  'right', 145, 95, 75, 45, 'y', +1),
    ("jog.x_plus",  'down',  85, 140, 60, 45, 'x', +1),
]
CLUSTER_SIZE = (230, 190)

class JogPanel(QWidget):
    """on_jog(trục, chiều) được gọi liên tục khi nhấn giữ nút"""
    def __init__(self, on_jog, interval_ms=20, parent=None):
        super().__init__(parent)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addStretch()
        self.arrow_buttons = []     # (nút, khoá ngôn ngữ) để đổi nhãn khi đổi ngôn ngữ
        cluster = set_role(QWidget(), "transparent")
        cluster.setFixedSize(*CLUSTER_SIZE)
        for key, kind, x, y, w, h, axis, sign in TRANSLATE_LAYOUT:
            btn = ArrowButton(tr(key), kind, cluster)
            self.arrow_buttons.append((btn, key))
            btn.setGeometry(x, y, w, h)
            enable_hold_repeat(btn, interval_ms)
            btn.clicked.connect(lambda _, a=axis, s=sign: on_jog(a, s))
        layout.addWidget(cluster)
        layout.addStretch()

    def retranslate_ui(self):
        for btn, key in self.arrow_buttons:
            btn.setText(tr(key))

    def set_hold_repeat(self, enabled):
        """True: nhấn giữ lặp lại liên tục (Basic Mode); False: mỗi lần bấm chỉ 1 lần (Step Mode)"""
        for btn, _ in self.arrow_buttons:
            btn.setAutoRepeat(enabled)

    def update(self):
        """Vẽ lại các mũi tên (khi đổi theme)"""
        super().update()
        for btn, _ in self.arrow_buttons:
            btn.update()
