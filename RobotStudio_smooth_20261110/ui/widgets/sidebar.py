import math
from PyQt5.QtWidgets import QAbstractButton
from PyQt5.QtGui import QPainter, QPainterPath, QPen, QFont, QPolygonF
from PyQt5.QtCore import Qt, QPointF, QRectF
from core.theme import qcolor

# ==========================================
# THANH ĐIỀU HƯỚNG BÊN TRÁI
#   - Icon vẽ bằng nét (QPainter) thay cho emoji: sắc nét, cùng kiểu, đổi màu theo theme
#   - Màu lấy từ theme: sidebar_text (thường), nav_active_bg / nav_active_text (đang chọn)
# ==========================================

ICON_SIZE = 22      # Cạnh khung vẽ icon (px)

def _hover_color():
    """Nền khi rê chuột: màu chữ của sidebar, rất trong"""
    c = qcolor("sidebar_text")
    c.setAlpha(36)
    return c

def draw_icon(p, kind, cx, cy, color, s=ICON_SIZE):
    """Vẽ icon nét tại tâm (cx, cy) trong khung s x s"""
    pen = QPen(color, 2.0)
    pen.setCapStyle(Qt.RoundCap)
    pen.setJoinStyle(Qt.RoundJoin)
    p.setPen(pen)
    p.setBrush(Qt.NoBrush)
    h = s / 2
    pt = lambda x, y: QPointF(cx + x * h, cy + y * h)     # toạ độ chuẩn hoá -1..1

    if kind == "home":
        p.drawPolyline(QPolygonF([pt(-0.95, -0.05), pt(0, -0.85), pt(0.95, -0.05)]))
        p.drawPolyline(QPolygonF([pt(-0.7, -0.25), pt(-0.7, 0.85), pt(0.7, 0.85), pt(0.7, -0.25)]))
        p.drawPolyline(QPolygonF([pt(-0.22, 0.85), pt(-0.22, 0.25), pt(0.22, 0.25), pt(0.22, 0.85)]))
    elif kind == "program":
        # Ký hiệu </> (lập trình)
        p.drawPolyline(QPolygonF([pt(-0.45, -0.6), pt(-0.95, 0), pt(-0.45, 0.6)]))
        p.drawPolyline(QPolygonF([pt(0.45, -0.6), pt(0.95, 0), pt(0.45, 0.6)]))
        p.drawLine(pt(0.2, -0.85), pt(-0.2, 0.85))
    elif kind == "setting":
        # Bánh răng 8 răng + lỗ giữa
        teeth, r_out, r_in = 8, 0.95, 0.68
        path = QPainterPath()
        for i in range(teeth * 4):
            ang = 2 * math.pi * (i - 0.5) / (teeth * 4)
            r = r_out if i % 4 in (1, 2) else r_in
            point = pt(r * math.cos(ang), r * math.sin(ang))
            path.moveTo(point) if i == 0 else path.lineTo(point)
        path.closeSubpath()
        p.drawPath(path)
        p.drawEllipse(pt(0, 0), 0.3 * h, 0.3 * h)
    elif kind == "move":
        # Mũi tên 4 hướng
        p.drawLine(pt(-0.95, 0), pt(0.95, 0))
        p.drawLine(pt(0, -0.95), pt(0, 0.95))
        a = 0.32
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            tip = pt(0.95 * dx, 0.95 * dy)
            p.drawPolyline(QPolygonF([pt(0.95 * dx - a * dx - a * dy, 0.95 * dy - a * dy - a * dx), tip,
                                      pt(0.95 * dx - a * dx + a * dy, 0.95 * dy - a * dy + a * dx)]))

class NavButton(QAbstractButton):
    """Nút điều hướng: icon nét + chữ, nền bo góc; đang chọn -> nền nổi (nav_active_bg)"""
    def __init__(self, icon_kind, parent=None):
        super().__init__(parent)
        self.icon_kind = icon_kind
        self.active = False
        self.setCursor(Qt.PointingHandCursor)
        self.setFixedSize(68, 62)

    def set_active(self, active):
        if self.active != active:
            self.active = active
            self.update()

    def enterEvent(self, event):
        self.update(); super().enterEvent(event)

    def leaveEvent(self, event):
        self.update(); super().leaveEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        if self.active:
            p.setPen(Qt.NoPen); p.setBrush(qcolor("nav_active_bg"))
            p.drawRoundedRect(rect, 14, 14)
            fg = qcolor("nav_active_text")
        else:
            if self.underMouse() or self.isDown():
                p.setPen(Qt.NoPen); p.setBrush(_hover_color())
                p.drawRoundedRect(rect, 14, 14)
            fg = qcolor("sidebar_text")
        draw_icon(p, self.icon_kind, rect.center().x(), rect.top() + 21, fg)
        font = QFont(); font.setPixelSize(11); font.setBold(True)
        p.setFont(font)
        p.setPen(fg)
        p.drawText(QRectF(rect.left(), rect.top() + 36, rect.width(), 20), Qt.AlignHCenter | Qt.AlignTop, self.text())

class PlayButton(QAbstractButton):
    """Nút tròn chạy / tạm dừng chương trình: hình tam giác hoặc 2 vạch, luôn cân giữa"""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.playing = False
        self.setCursor(Qt.PointingHandCursor)
        self.setFixedSize(52, 52)

    def set_playing(self, playing):
        if self.playing != playing:
            self.playing = playing
            self.update()

    def enterEvent(self, event):
        self.update(); super().enterEvent(event)

    def leaveEvent(self, event):
        self.update(); super().leaveEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        bg = qcolor("play_hover") if (self.underMouse() or self.isDown()) else qcolor("nav_active_bg")
        p.setPen(Qt.NoPen); p.setBrush(bg)
        p.drawEllipse(QRectF(self.rect()).adjusted(1, 1, -1, -1))
        p.setBrush(qcolor("nav_active_text"))
        c = QRectF(self.rect()).center()
        if self.playing:
            for dx in (-5.5, 2.5):
                p.drawRoundedRect(QRectF(c.x() + dx, c.y() - 8, 4, 16), 1.5, 1.5)
        else:
            # Tam giác cân giữa theo trọng tâm (lệch phải 1/3 chiều rộng để nhìn cân)
            w, hh = 15, 9
            x0 = c.x() - w / 3
            p.drawPolygon(QPolygonF([QPointF(x0, c.y() - hh), QPointF(x0 + w, c.y()), QPointF(x0, c.y() + hh)]))
