"""Live graph of one pot: grey = raw, green = filtered. Used by the pot tester and the master arm page."""
import collections

from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QWidget

from . import pot_test as pt

TRACE_S = 10.0


class Trace(QWidget):
    """Last TRACE_S seconds of one input, raw. y auto-zooms so noise is visible (at least 4 deg tall)."""

    def __init__(self, min_w=500, min_h=220):
        super().__init__()
        self.pts = collections.deque()
        self.setMinimumSize(min_w, min_h)

    def add(self, t, v, clean=None):
        """clean: the filtered value, None = draw the raw line only."""
        self.pts.append((t, v, clean))
        while self.pts and t - self.pts[0][0] > TRACE_S:
            self.pts.popleft()

    def clear(self):
        self.pts.clear()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#0d1117"))
        if len(self.pts) < 2:
            p.setPen(QColor("#6e7681"))
            p.drawText(self.rect(), Qt.AlignCenter, "chưa có số đo")
            return
        vs = [v for _, v, _ in self.pts]
        lo, hi = min(vs), max(vs)
        need = 4 * pt.COUNTS_PER_DEG
        if hi - lo < need:
            mid = (hi + lo) / 2
            lo, hi = mid - need / 2, mid + need / 2
        pad = (hi - lo) * 0.08
        lo, hi = lo - pad, hi + pad
        t1 = self.pts[-1][0]

        def xy(t, v):
            return QPointF(w - (t1 - t) / TRACE_S * w, h - (v - lo) / (hi - lo) * h)

        for rail in (0, pt.FULL):           # 0 V / 3.3 V lines when in view
            if lo <= rail <= hi:
                p.setPen(QPen(QColor("#ff7b72"), 1, Qt.DashLine))
                y = xy(t1, rail).y()
                p.drawLine(0, int(y), w, int(y))
        both = self.pts[-1][2] is not None
        p.setPen(QPen(QColor("#4b5563" if both else "#58a6ff"), 1.5))
        p.drawPolyline([xy(t, v) for t, v, _ in self.pts])
        if both:
            p.setPen(QPen(QColor("#3fb950"), 2.5))
            p.drawPolyline([xy(t, c) for t, _, c in self.pts if c is not None])
        p.setPen(QColor("#8b949e"))
        p.drawText(6, 16, f"{hi / pt.FULL * 3.3:.3f} V")
        p.drawText(6, h - 6, f"{lo / pt.FULL * 3.3:.3f} V   (cao {pt.deg(hi - lo):.1f}°, {TRACE_S:.0f} s gần nhất)")
