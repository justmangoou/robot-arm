"""Angle calibration measurements: four preset poses (low/high x near/far, tool parallel) to measure
the real arm with a phone level app.

For each pose the card shows the servo angles sent and what the model says the phone should read:
upper arm (shoulder -> elbow), forearm (elbow -> wrist) and the suction cup face (level, 0). The user
types what the phone really reads; "Lưu số đo" stores everything in settings.json "calib_meas" so
per-joint offset and scale can be fitted from it later.

Measured angles, as the phone reads them:
  upper arm: from vertical, + = leaning forward (towards where the tip is), - = leaning back
  forearm:   from horizontal (it is near level in these poses), + = the wrist end higher than the elbow
  tool body: side of the tool housing from vertical, + = bottom end in towards the base, - = out
             (0 = cup face level; m = real tool direction - 180)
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
MERGE = 4.0       # deg of a1+a2: measured poses this close are averaged into one correction
NEAR = 3.0        # existing wrist points this close to a measured pose are replaced by it
SPREAD = 20.0     # existing wrist points up to this far outside the measured poses get the edge correction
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
            "Thân đầu hút so với phương thẳng đứng (0 = song song), + = đầu dưới lệch vào gần đế, − = lệch ra xa đế.", "note", wrap=True))
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        for col, t in enumerate(["", "Tính toán (nếu tay máy đúng)", "Tay trên đo được (so với đứng)",
                                 "Cẳng tay đo được (so với ngang)", "Thân đầu hút đo được (so với đứng)"]):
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
        apply = button("Áp dụng: chỉnh cổ tay theo số đo đầu hút",
                       tip="Dùng cột \"đầu hút\" của các tư thế đã đo để sửa bảng bù cổ tay, rồi xóa cột đó để đo lại kiểm tra")
        apply.clicked.connect(self.apply)
        undo = button("Hoàn tác lần áp dụng trước")
        undo.clicked.connect(self.undo)
        self.msg = label("", "note", wrap=True)
        lay.addWidget(hrow(save, apply, undo))
        lay.addWidget(self.msg)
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
            f"{d['tip'][1]:.0f}) mm\nTay trên {lean(t[0])} · cẳng tay {rise(t[1])} · thân đầu hút thẳng đứng (0°)")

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

    def apply(self):
        """Fix the wrist correction table (Calib.wrist_pts, indexed by the forearm direction a1+a2)
        from the measured tool lean. Measured tool m = real tool direction - 180 (- = bottom end
        out, away from the base). The wrist servo is flipped (servo = ref - a3), so turning the tool
        back by m needs trim += m. Poses whose a1+a2 are within MERGE deg are averaged."""
        self.save()
        w = self.w
        meas = []
        for r in w.s.get("calib_meas") or []:
            m = r.get("meas") or [None] * 3
            if m[2] is None or "tilt" not in r:
                continue
            meas.append((90.0 - r["tilt"][1], m[2], r["name"]))
        if not meas:
            self.msg.setText("Chưa có số đo đầu hút nào để áp dụng.")
            return
        meas.sort()
        groups = []
        for a12, m, n in meas:
            if groups and a12 - groups[-1][0][-1] <= MERGE:
                groups[-1][0].append(a12)
                groups[-1][1].append(m)
                groups[-1][2].append(n)
            else:
                groups.append(([a12], [m], [n]))
        corr = [(sum(a) / len(a), sum(m) / len(m), "+".join(n)) for a, m, n in groups]
        cal = w.cal
        before = [list(p) for p in cal.wrist_pts]
        base = [list(p) for p in before] or [[0.0, cal.trim.get("wrist", 0.0)]]
        old = k.Calib(cal.upright, cal.trim, cal.flip, base)
        lo, hi = corr[0][0] - SPREAD, corr[-1][0] + SPREAD

        def fix(a12):
            if len(corr) == 1 or a12 <= corr[0][0]:
                return corr[0][1]
            for (x0, y0, _), (x1, y1, _) in zip(corr, corr[1:]):
                if a12 <= x1:
                    return y0 + (y1 - y0) * (a12 - x0) / (x1 - x0)
            return corr[-1][1]

        pts = [[p[0], p[1] + (fix(p[0]) if lo <= p[0] <= hi else 0.0)] for p in base
               if all(abs(p[0] - c[0]) > NEAR for c in corr)]
        pts += [[round(a, 1), old.trim_at(a) + m] for a, m, _ in corr]
        pts = sorted([round(a, 1), round(t, 3)] for a, t in pts)
        w.s["wrist_cal_prev"] = before
        cal.wrist_pts[:] = pts
        w.s["wrist_cal"] = cal.wrist_pts
        for name, _ in POSES:  # tool column measured again after the fix
            self.rows[name][1][2].setValue(-180.1)
        self.save()
        w.draw()
        self.msg.setText("Đã chỉnh bảng bù cổ tay theo " + ", ".join(f"{n} ({m:+.1f}°)" for _, m, n in corr)
                         + ". Đi lại từng tư thế, chỉ đo lại THÂN ĐẦU HÚT, gõ vào cột đó, Lưu. Còn lệch thì Áp dụng lần nữa; "
                         "lệch nhiều hơn trước thì bấm Hoàn tác.")

    def undo(self):
        w = self.w
        prev = w.s.get("wrist_cal_prev")
        if prev is None:
            self.msg.setText("Không có lần áp dụng nào để hoàn tác.")
            return
        w.cal.wrist_pts[:] = [list(p) for p in prev]
        w.s["wrist_cal"] = w.cal.wrist_pts
        w.s.pop("wrist_cal_prev", None)
        cfg.save_app(w.s)
        w.draw()
        self.msg.setText("Đã trả bảng bù cổ tay về như trước lần áp dụng.")
