"""Drawings: side view (arm, workspace, handles), top view (base).

Each view paints in the same "viewBox" units as the web page's SVGs, scaled to fit the widget,
so sizes and positions match the page."""
from __future__ import annotations

import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QFont, QImage, QPainter, QPainterPath, QPen, QTransform
from PySide6.QtWidgets import QSizePolicy, QWidget

from . import kinematics as k
from . import theme
from .theme import qc

SCALE = 0.85  # mm -> view units in the side view


def sx(x: float) -> float:
    return x * SCALE


def sy(z: float) -> float:
    return 360 - z * SCALE


class BoxView(QWidget):
    """A widget drawing in a fixed viewBox, kept at its aspect ratio (like SVG 'meet')."""

    VIEWBOX = (0.0, 0.0, 100.0, 100.0)

    def __init__(self, parent=None):
        super().__init__(parent)
        sp = QSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        sp.setHeightForWidth(True)
        self.setSizePolicy(sp)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, w):
        _, _, vw, vh = self.VIEWBOX
        return int(w * vh / vw)

    def transform(self) -> QTransform:
        vx, vy, vw, vh = self.VIEWBOX
        s = min(self.width() / vw, self.height() / vh)
        ox = (self.width() - vw * s) / 2 - vx * s
        oy = (self.height() - vh * s) / 2 - vy * s
        return QTransform(s, 0, 0, s, ox, oy)

    def to_view(self, pos) -> QPointF:
        inv, _ = self.transform().inverted()
        return inv.map(QPointF(pos))

    def begin(self) -> QPainter:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setTransform(self.transform())
        return p


def _font(px: float, bold=False) -> QFont:
    f = QFont(theme.UI_FAMILY)
    f.setPixelSize(max(1, int(round(px))))
    f.setBold(bold)
    return f


def _pen(color, width, dash=None, cap=Qt.RoundCap):
    pen = QPen(color, width)
    pen.setCapStyle(cap)
    pen.setJoinStyle(Qt.RoundJoin)
    if dash:
        pen.setDashPattern([d / width for d in dash])
    return pen


class SideView(BoxView):
    """Arm seen from the side. Mouse: drag a handle (J3, J4, tip) or click empty space."""

    VIEWBOX = (-170.0, -40.0, 470.0, 440.0)
    handle_pressed = Signal(int)          # idx 1..3
    dragged = Signal(int, float, float)   # idx, x mm, z mm (raw, before clamping)
    released = Signal()
    clicked = Signal(float, float)        # x mm, z mm

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)
        self.pts = k.chain(0, 0, 0)
        self.ghost = k.chain(0, 0, 0)
        self.ws_image: QImage | None = None
        self.z_lo, self.z_hi = 50.0, 220.0
        self.target = None
        self.drag_idx = None
        self.press_pos = None
        self.hint = "Kéo J3 / J4 / đầu hút · bấm chỗ trống để đi tới · xanh = với tới"

    def set_workspace(self, grid: np.ndarray | None, lean_grid: np.ndarray | None = None):
        """grid: reachable with the tool as chosen. lean_grid: reachable only by leaning the
        tool (drawn lighter)."""
        if grid is None:
            self.ws_image = None
        else:
            h, w = grid.shape
            rgba = np.zeros((h, w, 4), np.uint8)
            c = qc("ws")
            if lean_grid is not None:
                rgba[lean_grid] = (c.red(), c.green(), c.blue(), int(255 * 0.07))
            rgba[grid] = (c.red(), c.green(), c.blue(), int(255 * 0.16))
            self.ws_image = QImage(rgba.data, w, h, w * 4, QImage.Format_RGBA8888).copy()
        self.update()

    def paintEvent(self, _):
        p = self.begin()
        if self.ws_image is not None:
            p.drawImage(QRectF(sx(k.WS_X0), sy(k.WS_Z1), k.WS_W * k.WS_CELL * SCALE,
                               k.WS_H * k.WS_CELL * SCALE), self.ws_image)
        p.setPen(_pen(qc("floor"), 2, cap=Qt.FlatCap))
        p.drawLine(QPointF(-300, 360), QPointF(300, 360))
        for z, label, dy in ((self.z_lo, "thấp nhất", 15), (self.z_hi, "cao nhất", -5)):
            p.setPen(_pen(qc("warn"), 1.5, dash=[8, 6], cap=Qt.FlatCap))
            p.drawLine(QPointF(-300, sy(z)), QPointF(300, sy(z)))
            p.setFont(_font(12))
            p.drawText(QRectF(-100, sy(z) + dy - 13, 396, 16), Qt.AlignRight | Qt.AlignVCenter,
                       f"{label} {z:g} mm")
        p.setPen(Qt.NoPen)
        p.setBrush(qc("ghost"))
        p.drawRoundedRect(QRectF(-55, 300, 110, 60), 6, 6)
        self._polyline(p, self.ghost, qc("ghost"), 10)
        self._polyline(p, self.pts, qc("link"), 12)
        # joint labels
        p.setPen(Qt.NoPen)
        p.setBrush(qc("joint"))
        p.drawEllipse(QPointF(sx(self.pts[0][0]), sy(self.pts[0][1])), 8, 8)
        p.setFont(_font(12))
        p.setPen(qc("muted"))
        for i in range(3):
            x, z = self.pts[i]
            p.drawText(QPointF(sx(x) + 16, sy(z) + 4), f"J{i + 2}")
        if self.target is not None:
            tx, tz = sx(self.target[0]), sy(self.target[1])
            p.setBrush(Qt.NoBrush)
            p.setPen(_pen(qc("warn"), 2, dash=[4, 3], cap=Qt.FlatCap))
            p.drawEllipse(QPointF(tx, tz), 9, 9)
            p.setPen(_pen(qc("warn"), 1.5, cap=Qt.FlatCap))
            p.drawLine(QPointF(tx - 14, tz), QPointF(tx + 14, tz))
            p.drawLine(QPointF(tx, tz - 14), QPointF(tx, tz + 14))
        for idx, r, col, fill in ((1, 13, "joint", 0.35), (2, 13, "joint", 0.35), (3, 16, "pump", 0.3)):
            x, z = self.pts[idx]
            p.setBrush(qc(col, fill))
            p.setPen(_pen(qc(col), 2.5 if idx == 3 else 2))
            p.drawEllipse(QPointF(sx(x), sy(z)), r, r)
        p.setPen(qc("muted"))
        p.setFont(_font(12.5))
        p.drawText(QPointF(-164, -22), self.hint)
        p.end()

    @staticmethod
    def _polyline(p, pts, color, width):
        path = QPainterPath(QPointF(sx(pts[0][0]), sy(pts[0][1])))
        for x, z in pts[1:]:
            path.lineTo(sx(x), sy(z))
        p.setBrush(Qt.NoBrush)
        p.setPen(_pen(color, width))
        p.drawPath(path)

    def _mm(self, pos):
        v = self.to_view(pos)
        return v.x() / SCALE, (360 - v.y()) / SCALE, v

    def _hit(self, v):
        for idx, r in ((3, 16), (2, 13), (1, 13)):
            x, z = self.pts[idx]
            if math.hypot(v.x() - sx(x), v.y() - sy(z)) <= r + 4:
                return idx
        return None

    def mousePressEvent(self, e):
        if e.button() != Qt.LeftButton:
            return
        _, _, v = self._mm(e.position())
        idx = self._hit(v)
        if idx:
            self.drag_idx = idx
            self.setCursor(Qt.ClosedHandCursor)
            self.handle_pressed.emit(idx)
        else:
            self.press_pos = e.position()

    def mouseMoveEvent(self, e):
        x, z, v = self._mm(e.position())
        if self.drag_idx:
            self.dragged.emit(self.drag_idx, x, z)
        else:
            self.setCursor(Qt.OpenHandCursor if self._hit(v) else Qt.CrossCursor)

    def mouseReleaseEvent(self, e):
        if e.button() != Qt.LeftButton:
            return
        if self.drag_idx:
            self.drag_idx = None
            self.setCursor(Qt.CrossCursor)
            self.released.emit()
        elif self.press_pos is not None:
            d = e.position() - self.press_pos
            if math.hypot(d.x(), d.y()) < 6:
                x, z, _ = self._mm(e.position())
                self.clicked.emit(x, z)
        self.press_pos = None


class TopView(BoxView):
    """Base seen from above. Drag to turn it (emits the angle in the drawing's frame)."""

    VIEWBOX = (-110.0, -125.0, 220.0, 235.0)
    drag_angle = Signal(float)  # degrees, 0 = up, + = clockwise on screen
    drag_end = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.angle = 0.0       # drawn angle (already flipped for display)
        self.label = "0.0°"
        self.live = False      # drawn as a live reading (no sensor now: always False)
        self.dragging = False
        self.setCursor(Qt.PointingHandCursor)

    def paintEvent(self, _):
        p = self.begin()
        p.setPen(qc("muted"))
        p.setFont(_font(13))
        p.drawText(QPointF(-105, -108), "Từ trên (J1)")
        p.setBrush(Qt.NoBrush)
        p.setPen(_pen(qc("line"), 2))
        p.drawEllipse(QPointF(0, 0), 95, 95)
        p.setPen(Qt.NoPen)
        p.setBrush(qc("ghost"))
        p.drawEllipse(QPointF(0, 0), 30, 30)
        a = math.radians(self.angle)
        p.setPen(_pen(qc("ok") if self.live else qc("link"), 10))
        p.drawLine(QPointF(0, 0), QPointF(90 * math.sin(a), -90 * math.cos(a)))
        p.setPen(Qt.NoPen)
        p.setBrush(qc("joint"))
        p.drawEllipse(QPointF(0, 0), 7, 7)
        p.setPen(qc("text"))
        p.setFont(_font(14))
        p.drawText(QRectF(-110, 92, 220, 20), Qt.AlignCenter, self.label)
        p.end()

    def _emit(self, pos):
        v = self.to_view(pos)
        self.drag_angle.emit(math.degrees(math.atan2(v.x(), -v.y())))

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.dragging = True
            self._emit(e.position())

    def mouseMoveEvent(self, e):
        if self.dragging:
            self._emit(e.position())

    def mouseReleaseEvent(self, e):
        if e.button() == Qt.LeftButton and self.dragging:
            self.dragging = False
            self.drag_end.emit()
