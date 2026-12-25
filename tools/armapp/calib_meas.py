"""Angle calibration measurements: four preset poses (low/high x near/far, tool parallel) to measure
the real arm with a phone level app.

For each pose the card shows the servo angles sent and what the model says the phone should read:
upper arm (shoulder -> elbow), forearm (elbow -> wrist) and the suction cup face (level, 0). The user
types what the phone really reads; "Lưu số đo" stores everything in settings.json "calib_meas" so
per-joint offset and scale can be fitted from it later.

Measured angles, as the phone reads them:
  upper arm: from vertical, + = leaning forward (towards where the tip is), - = leaning back
  forearm:   from horizontal (it is near level in these poses), + = the wrist end higher than the elbow
  cup face:  from horizontal, + = the outer edge (away from the base) lower, - = higher
Stored "tilt" = the model's values in that same convention: [a1, 90 - (a1 + a2), 0].
"""
from __future__ import annotations

import time

import numpy as np
from PySide6.QtWidgets import QDoubleSpinBox, QGridLayout, QWidget

from . import kinematics as k
from . import settings as cfg

MARGIN = 8.0      # deg: presets keep every joint this far from its limits
INSET = 0.2       # presets sit this share of the reachable span in from its ends
POSES = [("A", "thấp, gần"), ("B", "thấp, xa"), ("C", "cao, gần"), ("D", "cao, xa")]


def presets(ranges, z_lo, z_hi, bend=1):
    """Four tip points (x, z) with the tool parallel (180), well inside the reachable area:
    two heights (low, high) x two reaches (near, far). Returns {name: (q, (x, z))}."""
    r = [(lo + MARGIN, hi - MARGIN) for lo, hi in ranges]
    if any(lo > hi for lo, hi in r):
        return {}

    def xs_at(z):
        return [x for x in np.arange(0.0, 360.0, 2.0) if k.ik_exact((x, z), 180.0, bend, r) is not None]

    zs = [z for z in np.arange(z_lo, z_hi + 1e-9, 2.0) if xs_at(z)]
    if not zs:
        return {}
    span = zs[-1] - zs[0]
    out = {}
    heights = {"low": zs[0] + INSET * span, "high": zs[-1] - INSET * span}
    for name, desc in POSES:
        z = heights["low" if "thấp" in desc else "high"]
        xs = xs_at(z)
        if not xs:
            continue
        x = xs[0] + INSET * (xs[-1] - xs[0]) if "gần" in desc else xs[-1] - INSET * (xs[-1] - xs[0])
        q = k.ik_exact((x, z), 180.0, bend, r)
        if q is not None:
            out[name] = (q, (float(x), float(z)))
    return out


def lean(v):
    """Lean in words for the card."""
    if abs(v) < 0.05:
        return "thẳng đứng (0°)"
    return f"nghiêng về trước {v:.1f}°" if v > 0 else f"ngả ra sau {-v:.1f}°"


def rise(v):
    """Forearm angle from horizontal, in words."""
    if abs(v) < 0.05:
        return "nằm ngang (0°)"
    return f"đầu cổ tay cao hơn khuỷu {v:.1f}°" if v > 0 else f"đầu cổ tay thấp hơn khuỷu {-v:.1f}°"


class CalibMeasure:
    def __init__(self, win):
        self.w = win
        self.sent = {}  # name -> what was sent for that preset (servo angles, tilts, tip)

    def card(self):
        from .main_window import Collapsible, Card, button, hrow, label  # noqa: PLC0415 (import cycle)
        w = self.w
        c = Card("Đo hiệu chỉnh góc", "để tay máy song song tốt hơn")
        box = Collapsible("Mở bảng đo")
        c.add(box)
        lay = box.inner
        lay.addWidget(label(
            "Bấm \"Tới A\" … \"Tới D\" (tay máy đi chậm tới tư thế đó, đầu hút song song theo tính toán). Đứng yên rồi đo "
            "bằng app thước thủy trên điện thoại: đặt dọc cánh tay trên (vai → khuỷu), dọc cẳng tay (khuỷu → cổ tay), "
            "và nằm trên mặt núm hút. Gõ số đo vào 3 ô của dòng đó, xong 4 dòng thì bấm \"Lưu số đo\".", "note", wrap=True))
        lay.addWidget(label(
            "Dấu: tay trên so với phương thẳng đứng, + = nghiêng về phía trước (phía đầu hút), − = ngả ra sau. "
            "Cẳng tay so với mặt ngang, + = đầu cổ tay cao hơn khuỷu, − = thấp hơn. "
            "Mặt núm hút so với mặt ngang, + = mép xa đế thấp hơn, − = mép xa đế cao hơn.", "note", wrap=True))
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        for col, t in enumerate(["", "Tính toán (nếu tay máy đúng)", "Tay trên đo được (so với đứng)",
                                 "Cẳng tay đo được (so với ngang)", "Mặt núm hút đo được"]):
            g.addWidget(label(t, "note"), 0, col)
        self.rows = {}
        saved = {m.get("name"): m for m in (w.s.get("calib_meas") or [])}
        for i, (name, desc) in enumerate(POSES, start=1):
            b = w._np(button(f"Tới {name} ({desc})"))
            b.clicked.connect(lambda _=False, n=name: self.go(n))
            info = label("–", "note", wrap=True)
            spins = []
            for j in range(3):
                s = QDoubleSpinBox()
                s.setRange(-180.0, 180.0)
                s.setDecimals(1)
                s.setSingleStep(0.1)
                s.setSuffix("°")
                s.setKeyboardTracking(False)
                s.setSpecialValueText("chưa đo")
                s.setMinimum(-180.1)  # the special value = not measured
                v = (saved.get(name) or {}).get("meas", [None] * 3)[j]
                s.setValue(-180.1 if v is None else v)
                spins.append(s)
            g.addWidget(b, i, 0)
            g.addWidget(info, i, 1)
            for j, s in enumerate(spins):
                g.addWidget(s, i, 2 + j)
            self.rows[name] = (info, spins)
            if name in saved:
                self.sent[name] = {kk: saved[name][kk] for kk in ("servo", "tilt", "tip") if kk in saved[name]}
                self._show(name)
        gw = QWidget()
        gw.setLayout(g)
        lay.addWidget(gw)
        save = button("Lưu số đo")
        save.clicked.connect(self.save)
        self.msg = label("", "note", wrap=True)
        lay.addWidget(hrow(save, 12, self.msg))
        return c

    def go(self, name):
        w = self.w
        if not w.ready():
            return
        q0 = w.pose()
        p = presets(w.ranges(), *w.z_band(), bend=1 if q0[1] >= 0 else -1)
        if name not in p:
            self.msg.setText(f"Không tìm được tư thế {name} trong giới hạn khớp / vùng làm việc hiện tại.")
            return
        q, (x, z) = p[name]
        w.stop_lift()
        w._pad_finish(send_final=False)
        w.side.target = (x, z)
        w.set_arm(q, False)  # the board glides there at its own speed limits
        self.sent[name] = {"servo": [round(v, 2) for v in w.cal.servos(q)],
                           "tilt": [round(q[0], 2), round(90.0 - q[0] - q[1], 2), 0.0],
                           "tip": [round(x, 1), round(z, 1)]}
        self._show(name)
        w.ik(f"Đo hiệu chỉnh: tư thế {name}, đầu hút ({x:.0f}, {z:.0f}) mm. Chờ tay đứng yên rồi đo.")

    def _show(self, name):
        d = self.sent.get(name)
        if not d:
            return
        sv, t = d["servo"], d["tilt"]
        self.rows[name][0].setText(
            f"Lệnh servo vai {sv[0]:.1f}°, khuỷu {sv[1]:.1f}°, cổ tay {sv[2]:.1f}° · đầu hút ({d['tip'][0]:.0f}, "
            f"{d['tip'][1]:.0f}) mm\nTay trên {lean(t[0])} · cẳng tay {rise(t[1])} · mặt núm hút nằm ngang (0°)")

    def save(self):
        w = self.w
        out = []
        for name, _ in POSES:
            meas = [None if s.value() <= -180.05 else round(s.value(), 1) for s in self.rows[name][1]]
            d = self.sent.get(name)
            if d is None and all(m is None for m in meas):
                continue
            row = {"name": name, "meas": meas, "time": time.strftime("%Y-%m-%d %H:%M")}
            if d:
                row.update(d)
            out.append(row)
        w.s["calib_meas"] = out
        cfg.save_app(w.s)
        missing = [r["name"] for r in out if None in r["meas"] or "servo" not in r]
        self.msg.setText("Đã lưu." + (f" Còn thiếu: {', '.join(missing)}." if missing else " Đủ 4 tư thế."))
