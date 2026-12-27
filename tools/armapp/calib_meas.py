"""Full angle calibration card: a picture of what to measure, 9 arm poses + 6 J4 poses (+ any pose the
user adds), then one fit for shoulder, elbow and J4 (calib_fit.py) with a report, apply and undo.

Rows are kept in settings.json "calib_rows" as the servo angles sent and what the phone / ruler read,
so they stay valid after "Áp dụng" (they do not depend on the calibration that was used to get there).
They are NOT valid any more after a servo or its horn was taken off and mounted again.
"""
from __future__ import annotations

import copy
import math
import time

import numpy as np
from PySide6.QtCore import QPointF, QRectF, QRegularExpression, Qt, QTimer, Signal
from PySide6.QtGui import QRegularExpressionValidator
from PySide6.QtWidgets import (QAbstractItemView, QHBoxLayout, QHeaderView, QLineEdit, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QWidget)

from . import calib_fit as fitm
from . import kinematics as k
from . import settings as cfg
from .theme import qc
from .views import BoxView, _font, _pen

MARGIN = 8.0        # deg: arm poses keep every joint this far from its limits
INSET = 0.12        # arm poses sit this share of the reachable span in from its ends
J4_STEPS = (-16.0, -8.0, 0.0, 8.0, 16.0)  # deg of servo around "tool vertical", for the J4 rows
J4_MARGIN = 2.0     # deg: J4 rows stay this far inside the wrist limits
J4_RUNUP = 5.0      # deg: J4 rows are always reached from the same side, coming this far
SPEED = 20.0        # deg/s: fastest joint while going to a pose
FAR_OFF = 20.0      # deg between typed and expected: ask, it is mostly a wrong sign
STILL = 0.35        # deg: the arm counts as still at the row's pose within this
FIELDS = ("up", "fore", "tool", "h")
NAMES = {"up": "① Tay trên", "fore": "② Cẳng tay", "tool": "③ Thân đầu hút", "h": "④ Cao đầu hút"}
# The user types exactly what the iPhone shows (standing so that the suction head is on the right, as in
# the picture). Phone upright (1, 3): leaning right = +. Phone lying with its top end to the right (2):
# top end down = +, which is the opposite of "fore" (+ = wrist end higher) in calib_fit.py.
PHONE = {"up": 1.0, "fore": -1.0, "tool": 1.0, "h": 1.0}


class NumBox(QLineEdit):
    """A box to type one number into: click, type, Enter. Empty = not measured. Takes "," and "."."""

    typed = Signal()
    entered = Signal()
    focused = Signal()

    def __init__(self):
        super().__init__()
        self.setPlaceholderText("chưa đo")
        self.setValidator(QRegularExpressionValidator(QRegularExpression(r"[-+−–]?\d{0,3}([.,]\d{0,2})?"), self))
        self.setFixedWidth(110)
        self.textEdited.connect(lambda _t: self.typed.emit())
        self._fresh = False

    def value(self):
        try:
            return float(self.text().replace(",", ".").replace("\u2212", "-").replace("\u2013", "-"))
        except ValueError:
            return None

    def setValue(self, v):
        self.setText("" if v is None else f"{v + 0.0:.1f}".replace("-0.0", "0.0"))

    def focusInEvent(self, e):
        super().focusInEvent(e)
        self._fresh = True
        self.selectAll()
        self.focused.emit()

    def mouseReleaseEvent(self, e):
        super().mouseReleaseEvent(e)
        if self._fresh:  # first click into the box: whole number selected, typing replaces it
            self.selectAll()
        self._fresh = False

    def keyPressEvent(self, e):
        if e.key() in (Qt.Key_Return, Qt.Key_Enter):  # also when the box is empty (validator would block it)
            self.entered.emit()
            return
        super().keyPressEvent(e)


def arm_poses(ranges, z_lo, z_hi, bend=1):
    """[(name, description, tilts)]: three heights x three reaches, tool vertical."""
    r = [(lo + MARGIN, hi - MARGIN) for lo, hi in ranges]
    if any(lo > hi for lo, hi in r):
        return []

    def xs_at(z):
        return [x for x in np.arange(0.0, 360.0, 2.0) if k.ik_exact((x, z), 180.0, bend, r) is not None]

    zs = [z for z in np.arange(z_lo, z_hi + 1e-9, 2.0) if len(xs_at(z)) >= 10]
    if not zs:
        return []
    out = []
    for zn, zf in (("thấp", INSET), ("giữa", 0.5), ("cao", 1 - INSET)):
        z = zs[0] + zf * (zs[-1] - zs[0])
        xs = xs_at(z)
        for xn, xf in (("gần", INSET), ("vừa", 0.5), ("xa", 1 - INSET)):
            # by index, not by distance: the reachable reaches can have a gap in between
            q = k.ik_exact((xs[round(xf * (len(xs) - 1))], z), 180.0, bend, r) if xs else None
            if q is not None:
                out.append((str(len(out) + 1), f"{zn}, {xn}", q))
    return out


class Figure(BoxView):
    """The arm in the pose to measure, with the phone drawn where it has to be held."""

    VIEWBOX = (0.0, 0.0, 560.0, 400.0)

    def __init__(self):
        super().__init__()
        self.q = (0.0, 60.0, 30.0)
        self.meas = {}
        self.active = "up"
        self.title = ""
        self.setMinimumSize(420, 300)

    def paintEvent(self, _):
        p = self.begin()
        S = 0.95
        pts = k.chain(*self.q)
        ox = 150.0 - 0.35 * S * min(0.0, min(x for x, _ in pts))

        def V(pt):
            return QPointF(ox + pt[0] * S, 365 - pt[1] * S)

        def text(pos, t, color, size=13.0, bold=False):
            p.setPen(qc(color))
            p.setFont(_font(size, bold))
            p.drawText(pos, t)

        p.setPen(_pen(qc("floor"), 2, cap=Qt.FlatCap))
        p.drawLine(QPointF(0, 365), QPointF(560, 365))
        p.setPen(Qt.NoPen)
        p.setBrush(qc("ghost"))
        p.drawRoundedRect(QRectF(ox - 45, 365 - 62, 90, 62), 5, 5)
        P = [V(a) for a in pts]
        p.setPen(_pen(qc("ghost"), 12))
        p.drawLine(QPointF(ox, 330), P[0])
        for a, b, w in ((0, 1, 15), (1, 2, 13), (2, 3, 11)):
            p.setPen(_pen(qc("link"), w))
            p.drawLine(P[a], P[b])
        p.setPen(Qt.NoPen)
        p.setBrush(qc("joint"))
        for a in P[:3]:
            p.drawEllipse(a, 6, 6)
        p.setBrush(qc("pump"))
        p.drawEllipse(P[3], 9, 4)

        # (field, link, reference direction, number, joint names)
        for key, a, b, ref, num in (("up", 0, 1, (0, -1), "①"), ("fore", 1, 2, (1, 0), "②"), ("tool", 2, 3, (0, 1), "③")):
            on = key == self.active
            A, B = P[a], P[b]
            d = B - A
            L = math.hypot(d.x(), d.y()) or 1.0
            u = QPointF(d.x() / L, d.y() / L)
            n = QPointF(u.y(), -u.x())  # the side the phone lies on
            if (n.x() > 0 if key == "up" else n.y() > 0):  # upper arm: always the outer (left) edge, the inside is blocked
                n = -n
            if key == "tool":
                n = QPointF(1, 0) if abs(u.y()) > 0.5 else QPointF(0, -1)
            c = (A + B) / 2 + n * 17
            p.save()
            p.translate(c)
            p.rotate(math.degrees(math.atan2(d.y(), d.x())))
            p.setBrush(qc("accent", 0.85 if on else 0.18))
            p.setPen(_pen(qc("accent"), 2 if on else 1))
            p.drawRoundedRect(QRectF(-31, -8, 62, 16), 4, 4)
            p.setBrush(qc("text"))  # the camera end of the phone
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(-24 if key == "tool" else 24, 0), 3.4, 3.4)
            p.restore()
            text(c + n * 20 + QPointF(-8, 5), num, "accent" if on else "muted", 19 if on else 15, on)
            if on:
                R = QPointF(*ref)
                p.setPen(_pen(qc("warn"), 1.6, dash=[6, 4], cap=Qt.FlatCap))
                p.drawLine(A - R * 25, A + R * 105)
                a0 = math.degrees(math.atan2(-R.y(), R.x()))
                a1 = math.degrees(math.atan2(-u.y(), u.x()))
                sweep = (a1 - a0 + 180) % 360 - 180
                p.setPen(_pen(qc("warn"), 2.4, cap=Qt.FlatCap))
                p.setBrush(Qt.NoBrush)
                p.drawArc(QRectF(A.x() - 58, A.y() - 58, 116, 116), int(a0 * 16), int(sweep * 16))
                m = self.meas.get(key)
                if m is not None:  # the real link as measured
                    ang = {"up": 90 - m, "fore": m, "tool": -90 + (-m)}[key]
                    e = A + QPointF(math.cos(math.radians(ang)), -math.sin(math.radians(ang))) * L
                    p.setPen(_pen(qc("ok"), 3, dash=[7, 5], cap=Qt.FlatCap))
                    p.drawLine(A, e)
        on = self.active == "h"
        x = P[3].x() + 34
        p.setPen(_pen(qc("warn" if on else "muted"), 2.2 if on else 1.2))
        p.drawLine(QPointF(x, 365), QPointF(x, P[3].y()))
        p.drawLine(QPointF(x - 7, P[3].y()), QPointF(x + 7, P[3].y()))
        text(QPointF(x + 9, (365 + P[3].y()) / 2 + 5), "④", "warn" if on else "muted", 19 if on else 15, on)
        text(QPointF(10, 20), self.title, "text", 14.5, True)
        text(QPointF(10, 40), {"up": "① Điện thoại ĐỨNG, camera ở trên, áp cạnh NGOÀI (bên trái) tay trên",
                               "fore": "② Điện thoại NẰM trên cẳng tay, đầu camera bên PHẢI, nút nguồn ở dưới",
                               "tool": "③ Điện thoại ĐỨNG, camera ở trên, áp vào thân đầu hút (như ①)",
                               "h": "④ Thước dựng đứng: mặt bàn đặt đế → mặt dưới giác hút"}[self.active], "muted", 13)
        text(QPointF(10, 392), "chấm trên điện thoại: đầu có camera · đỏ: góc phải đọc · xanh lá đứt: số bạn vừa gõ", "muted", 12)
        p.end()


class CalibMeasure:
    def __init__(self, win):
        self.w = win
        self.plan = []      # [{"name", "desc", "kind", "q" or "servo"}]
        self.cur = None     # row name
        self.active = None  # row the arm was last sent to, and is standing at
        self.going = None   # row the arm is on its way to; stays set if the move was stopped
        self.order, self.exp, self.redo = [], dict.fromkeys(FIELDS, 0.0), {}
        self.rows = win.s.get("calib_rows")
        if self.rows is None:  # first time: the A-D measurements of the older card still count
            self.rows = []
            for m in win.s.get("calib_meas") or []:
                v = m.get("meas") or [None] * 3
                if "servo" in m and v[0] is not None and v[1] is not None:
                    self.rows.append({"name": m["name"], "desc": "đo ở bảng cũ", "kind": "arm", "servo": m["servo"],
                                      "up": v[0], "fore": v[1], "tool": v[2], "h": None, "time": m.get("time", "")})

    # ---------- UI ----------

    def card(self):
        from .main_window import Card, Collapsible, button, hrow, label  # noqa: PLC0415 (import cycle)
        w = self.w
        c = Card("Hiệu chỉnh góc đầy đủ", "vai · khuỷu · cổ tay J4")
        self.box = Collapsible("Mở bảng hiệu chỉnh (15 tư thế, khoảng 20 phút)")
        self.box.btn.toggled.connect(lambda on: on and self.refresh())
        c.add(self.box)
        lay = self.box.inner
        lay.addWidget(label(
            "Servo KHÔNG báo góc về: mọi số góc trong app, kể cả J4, là góc app RA LỆNH. Muốn biết góc thật phải đo. "
            "Vừa thay servo hoặc tháo khâu: làm mục \"Thay servo cổ tay\" bước ①② trước, rồi mới đo ở đây. "
            "Không mang vật khi đo.", "note", wrap=True))
        how = label("Đứng sao cho đầu hút ở bên PHẢI, như hình. Bấm vào ô, gõ ĐÚNG số iPhone hiện, kể cả dấu trừ, rồi Enter "
                    "để sang ô kế. App tự đổi dấu.", wrap=True)
        how.setStyleSheet("font-weight:600")
        lay.addWidget(how)
        body = QWidget()
        row = QHBoxLayout(body)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(16)
        self.fig = Figure()
        row.addWidget(self.fig, 11)
        side = QWidget()
        right = QVBoxLayout(side)
        right.setContentsMargins(0, 0, 0, 0)
        row.addWidget(side, 10)
        lay.addWidget(body)

        self.head = label("", wrap=True)
        self.head.setStyleSheet("font-weight:700; font-size:15px")
        right.addWidget(self.head)
        self.go_btn = w._np(button("▶ Đưa tay tới tư thế này", "primary"))
        self.go_btn.clicked.connect(lambda: self.go(self.cur))
        stop = button("Dừng", "danger")
        stop.clicked.connect(w.stop_all)
        right.addWidget(hrow(self.go_btn, stop))
        self.spin, self.hint = {}, {}
        for key in FIELDS:
            s = NumBox()
            s.typed.connect(lambda kk=key: self._focus(kk))
            s.focused.connect(lambda kk=key: self._focus(kk))
            s.entered.connect(lambda kk=key: self._enter(kk))
            h = label("", "note", wrap=True)
            nm = button(NAMES[key], tip="Bấm để xem trên hình")
            nm.setMinimumWidth(130)
            nm.clicked.connect(lambda _=False, kk=key: (self.spin[kk].setFocus(), self._focus(kk)))
            self.spin[key], self.hint[key] = s, h
            line = QWidget()
            ll = QHBoxLayout(line)
            ll.setContentsMargins(0, 0, 0, 0)
            ll.addWidget(nm)
            ll.addWidget(s)
            ll.addWidget(h, 1)
            right.addWidget(line)
        prev, nxt = button("◀ Trước"), button("Bỏ qua ▶")
        prev.clicked.connect(lambda: self.step(-1))
        nxt.clicked.connect(lambda: self.step(1))
        save = button("Lưu dòng này")
        save.clicked.connect(lambda: self.save_row())
        save_go = w._np(button("Lưu và ĐI TIẾP tư thế sau ▶", "primary", tip="Tay máy sẽ chạy ngay sang tư thế kế tiếp"))
        save_go.clicked.connect(self.save_and_go)
        right.addWidget(hrow(prev, nxt, save))
        right.addWidget(hrow(save_go))
        self.msg = label("", "note", wrap=True)
        right.addWidget(self.msg)
        right.addStretch(1)

        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["Tư thế", "Lệnh servo vai / khuỷu / J4", "① iPhone (tính)", "② iPhone (tính)",
                                              "③ iPhone (tính)", "④ đo (tính)", "Ghi chú"])
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMinimumHeight(330)
        self.table.cellClicked.connect(lambda r, _c: self.select(self.order[r]))
        lay.addWidget(self.table)
        add = w._np(button("+ Thêm tư thế tay đang đứng", tip="Lái tay tới tư thế bất kỳ bằng tay cầm rồi bấm, đo như các dòng khác"))
        add.clicked.connect(self.add_here)
        clear = button("Xóa số đo dòng này")
        clear.clicked.connect(self.clear_row)
        fresh = button("Bắt đầu lượt đo mới", tip="Xóa hết số đo (dùng khi vừa tháo / lắp lại servo, hoặc để đo kiểm tra sau khi áp dụng)")
        fresh.clicked.connect(self.fresh)
        lay.addWidget(hrow(add, clear, fresh))
        calc = button("Tính thử (chưa đổi gì)", "primary")
        calc.clicked.connect(self.calc)
        self.apply_btn = w._np(button("Áp dụng cho cả ba khớp"))
        self.apply_btn.clicked.connect(self.apply)
        undo = w._np(button("Hoàn tác lần áp dụng trước"))
        undo.clicked.connect(self.undo)
        lay.addWidget(hrow(calc, self.apply_btn, undo))
        self.report = label("", wrap=True)
        lay.addWidget(self.report)
        return c

    # ---------- rows ----------

    def _row(self, name):
        return next((r for r in self.rows if r["name"] == name), None)

    def _planned(self, name):
        return next((p for p in self.plan if p["name"] == name), None)

    def _store(self):
        self.w.s["calib_rows"] = self.rows
        cfg.save_app(self.w.s)

    def _make_plan(self):
        """The poses for today's limits and height band. Rows already measured keep their own angles."""
        w = self.w
        if not w.arm_ready():
            return
        rng = w.ranges()
        self.plan = [{"name": n, "desc": d, "kind": "arm", "q": q} for n, d, q in arm_poses(rng, *w.z_band())]
        if self.plan:
            q = self.plan[len(self.plan) // 2]["q"]
            sv = w.cal.servos(q)
            j = w.joints["wrist"]
            lo, hi = j.lo + J4_MARGIN, j.hi - J4_MARGIN
            mid = max(lo - J4_STEPS[0], min(hi - J4_STEPS[-1], sv[2])) if hi - lo >= 32 else (lo + hi) / 2
            span = min(1.0, (hi - lo) / 32)
            for i, d in enumerate(J4_STEPS, start=1):
                self.plan.append({"name": f"J4-{i}", "desc": "chỉ xoay J4, chỉ cần đo ③", "kind": "j4",
                                  "servo": [sv[0], sv[1], mid + d * span]})
            self.plan.append({"name": "J4-rơ", "desc": "như J4-3 nhưng tới từ phía kia, chỉ cần đo ③", "kind": "j4back",
                              "servo": [sv[0], sv[1], mid]})

    def joints_changed(self):
        """The board has told its joints / limits: the poses to measure depend on them."""
        if self.box.btn.isChecked() and self.w.arm_ready():
            if not self.plan:
                self.cur = None  # opened before the board answered: start at the first pose to measure
            self.refresh()

    def refresh(self):
        self._make_plan()
        self.order = [p["name"] for p in self.plan] + [r["name"] for r in self.rows if not self._planned(r["name"])]
        if self.cur not in self.order:
            self.cur = next((n for n in self.order if not self._done(n)), self.order[0] if self.order else None)
        redo = self.redo
        self.table.setRowCount(len(self.order))
        self.table.setMinimumHeight(min(620, 34 + 31 * max(4, len(self.order))))
        for i, n in enumerate(self.order):
            r, p = self._row(n), self._planned(n)
            desc = (r or p).get("desc", "")
            servo = r["servo"] if r and r.get("servo") else self._servo_of(p)
            e = fitm.expected(self.w.cal, servo)
            cells = [f"{'✔ ' if self._done(n) else ''}{n} ({desc})", " / ".join(f"{v:.1f}" for v in servo)]
            for key in FIELDS:
                v = r.get(key) if r else None
                g = PHONE[key]
                cells.append(("–" if v is None else f"{v * g + 0.0:.1f}") + f"  ({e[key] * g + 0.0:.1f})")
            cells.append("ĐO LẠI: " + redo[n] if n in redo else (r or {}).get("time", ""))
            for c, t in enumerate(cells):
                it = QTableWidgetItem(t)
                if n in redo:
                    it.setForeground(qc("warn"))
                elif self._done(n):
                    it.setForeground(qc("ok"))
                self.table.setItem(i, c, it)
        self.table.resizeColumnsToContents()
        self.select(self.cur)

    def _servo_of(self, p):
        return [round(v, 1) for v in (p["servo"] if "servo" in p else self.w.cal.servos(p["q"]))]

    def _done(self, n):
        r = self._row(n)
        if r is None:
            return False
        need = ("up", "fore", "tool") if r["kind"] == "arm" else ("tool",)
        return all(r.get(kk) is not None for kk in need)

    def select(self, name):
        if name is None:
            self.head.setText("Kết nối board để app tính các tư thế đo.")
            return
        self.cur = name
        r, p = self._row(name), self._planned(name)
        kind = (r or p)["kind"]
        servo = r["servo"] if r and r.get("servo") else self._servo_of(p)
        self.exp = fitm.expected(self.w.cal, servo)
        done = sum(self._done(n) for n in self.order)
        self.head.setText(f"Tư thế {name}: {(r or p).get('desc', '')} · đã đo {done}/{len(self.order)}")
        self.table.selectRow(self.order.index(name))
        for key, s in self.spin.items():
            v = r.get(key) if r else None
            s.setValue(None if v is None else v * PHONE[key])
            s.setEnabled(kind == "arm" or key == "tool")
            self.hint[key].setText(self._say(key, self.exp[key]) if kind == "arm" or key == "tool" else "không cần đo ở dòng này")
        self.fig.q = self.w.cal.tilts(servo)
        self.fig.title = f"Tư thế {name}"
        self._focus("up" if kind == "arm" else "tool")

    @staticmethod
    def _say(key, v):
        if key == "h":
            return f"app tính {v:.0f} mm (không bắt buộc, dùng để kiểm tra)"
        v = v * PHONE[key]
        side = {"up": ("nghiêng phải", "nghiêng trái"), "fore": ("đầu máy chúc xuống", "đầu máy ngóc lên"),
                "tool": ("nghiêng phải", "nghiêng trái")}[key]
        return f"iPhone sẽ hiện khoảng {round(v) or 0:+d}°" + (f" ({side[v < 0]})" if abs(v) >= 1 else " (gần thẳng)")

    def _focus(self, key):
        self.fig.active = key
        self.fig.meas = {kk: s.value() * PHONE[kk] for kk, s in self.spin.items() if s.value() is not None}
        self.fig.update()

    def _enter(self, key):
        """Enter: on to the next box; after the last one the row is saved (the arm does not move)."""
        rest = [kk for kk in FIELDS[FIELDS.index(key) + 1:] if self.spin[kk].isEnabled()]
        if rest:
            self.spin[rest[0]].setFocus()
        elif self.save_row():
            self.msg.setText(f"Đã lưu tư thế {self.cur}. Bấm \"Lưu và ĐI TIẾP\" để tay sang tư thế sau.")

    def step(self, d):
        if self.cur in self.order:
            self.select(self.order[max(0, min(len(self.order) - 1, self.order.index(self.cur) + d))])

    def _still_there(self, servo):
        w = self.w
        return w.lift_timer is None and all(abs(w.angle_of(n) - v) <= STILL for n, v in zip(k.ARM, servo))

    def save_row(self):
        name = self.cur
        if name is None:
            return False
        # stored in the convention of calib_fit.py, not the phone's
        vals = {kk: None if s.value() is None else round(s.value() * PHONE[kk], 1) for kk, s in self.spin.items()}
        old, p = self._row(name), self._planned(name)
        if all(v is None for v in vals.values()):
            self.msg.setText("Chưa gõ số đo nào cho dòng này.")
            return False
        if self.going == name:
            self.msg.setText("Tay chưa tới tư thế này (đang đi hoặc đã bị dừng). Bấm \"Đưa tay tới\" rồi đo lại.")
            return False
        if self.active and self.active["name"] == name:
            if not self._still_there(self.active["servo"]):
                self.msg.setText("Tay chưa tới nơi, hoặc đã rời tư thế này sau khi tới. Bấm \"Đưa tay tới\" rồi đo lại.")
                return False
            servo = self.active["servo"]
        elif old and old.get("servo"):
            servo = old["servo"]  # only correcting typed numbers of a pose measured earlier
        else:
            self.msg.setText("Bấm \"Đưa tay tới tư thế này\" trước, rồi mới đo.")
            return False
        e = fitm.expected(self.w.cal, servo)
        odd = [f"{NAMES[kk]}: gõ {vals[kk] * PHONE[kk]:+.1f}°, app tính khoảng {e[kk] * PHONE[kk]:+.1f}°" for kk in ("up", "fore", "tool")
               if vals[kk] is not None and abs(vals[kk] - e[kk]) > FAR_OFF]
        if odd and not self.w.confirm("Số đo khác xa app tính:\n• " + "\n• ".join(odd) + "\n\nThường do gõ thiếu dấu trừ, cầm "
                                      "ngược đầu điện thoại, hoặc điện thoại đổi mốc 0 khi nghiêng nhiều (số lệch đúng 90°)."
                                      "\n\nVẫn lưu?"):
            return False
        src = old or p
        row = {"name": name, "desc": src.get("desc", ""), "kind": src["kind"], "servo": [round(v, 2) for v in servo],
               **vals, "time": time.strftime("%Y-%m-%d %H:%M")}
        self.rows = [r for r in self.rows if r["name"] != name] + [row]
        self.redo.pop(name, None)
        self._store()
        self.refresh()
        self.msg.setText(f"Đã lưu tư thế {name}.")
        return True

    def save_and_go(self):
        if not self.save_row():
            return
        i = self.order.index(self.cur)
        nxt = next((n for n in self.order[i + 1:] + self.order[:i] if not self._done(n)), None)
        if nxt is None:
            self.msg.setText("Đã đo hết các tư thế. Bấm \"Tính thử\".")
            return
        self.select(nxt)
        self.go(nxt)

    def clear_row(self):
        self.rows = [r for r in self.rows if r["name"] != self.cur]
        self._store()
        self.refresh()

    def fresh(self):
        if self.rows and not self.w.confirm("Xóa toàn bộ số đo để đo lượt mới? (Hiệu chỉnh đang dùng không đổi)"):
            return
        self.w.s["calib_rows_prev"] = self.rows
        self.rows, self.redo, self.active, self.cur = [], {}, None, None
        self._store()
        self.report.setText("")
        self.refresh()

    def add_here(self):
        w = self.w
        if not w.ready() or w.lift_timer is not None:
            return
        i = 1 + max([int(r["name"][1:]) for r in self.rows if r["name"][:1] == "T" and r["name"][1:].isdigit()], default=0)
        servo = [round(w.angle_of(n), 2) for n in k.ARM]
        self.rows.append({"name": f"T{i}", "desc": "tự thêm", "kind": "arm", "servo": servo, **dict.fromkeys(FIELDS), "time": ""})
        self.active = {"name": f"T{i}", "servo": servo}
        self.cur = f"T{i}"
        self._store()
        self.refresh()
        self.msg.setText("Đã thêm tư thế đang đứng. Đo rồi bấm Lưu dòng này.")

    # ---------- moving ----------

    def go(self, name):
        w = self.w
        if name is None or not w.ready():
            return
        if w.master.on:
            self.msg.setText("Đang ở chế độ TAY MASTER. Về điều khiển Xbox trước.")
            return
        r, p = self._row(name), self._planned(name)
        servo = [round(v, 1) for v in (r["servo"] if r and r.get("servo") else self._servo_of(p))]
        for n, v in zip(k.ARM, servo):
            if not w.joints[n].lo - 0.05 <= v <= w.joints[n].hi + 0.05:
                self.msg.setText(f"Tư thế {name} nằm ngoài giới hạn {n} hiện tại ({v:.1f}°). Bỏ qua dòng này.")
                return
        kind = (r or p)["kind"]
        w.stop_lift()
        w._pad_finish(send_final=False)
        if hasattr(w, "auto"):
            w.auto.abort()
        goal = w.cal.tilts(servo)
        legs = self._route(w.pose(), goal)
        if legs is None:
            self.msg.setText("Đường tới tư thế này đi quá thấp. Nâng đầu hút lên cao bằng tay cầm (giữ Y) rồi bấm lại.")
            return
        if kind != "arm":  # always arrive from the same side, so the play of J4 sits the same way
            d = -J4_RUNUP if kind == "j4" else J4_RUNUP
            j = w.joints["wrist"]
            pre = [servo[0], servo[1], max(j.lo, min(j.hi, servo[2] + d))]
            legs[-1] = w.cal.tilts(pre)
            legs.append(goal)
        self.active, self.going = None, name
        self._run(legs, name, servo)

    def _route(self, q0, q1):
        """Joint-space legs that never dip under the lower of the two ends (or the working height)."""
        floor = min(self.w.z_band()[0], k.chain(*q0)[3][1], k.chain(*q1)[3][1]) - 1.0

        def low(a, b):
            return min(min(z for _, z in k.chain(*[u + (v - u) * f for u, v in zip(a, b)])[2:]) for f in np.linspace(0, 1, 40))

        if low(q0, q1) >= floor:
            return [q1]
        for p in sorted((p["q"] for p in self.plan if "q" in p), key=lambda q: -k.chain(*q)[3][1]):
            if low(q0, p) >= floor and low(p, q1) >= floor:
                return [p, q1]
        return None

    def _run(self, legs, name, servo):
        w = self.w
        path, a = [], list(w.pose())
        for b in legs:
            n = max(5, math.ceil(math.pi / 2 * max(abs(v - u) for u, v in zip(a, b)) / SPEED / 0.02))
            path += [[u + (v - u) * (1 - math.cos(math.pi * i / n)) / 2 for u, v in zip(a, b)] for i in range(1, n + 1)]
            a = list(b)
        state = {"i": 0, "prev": w.pose()}

        def tick():
            q = path[state["i"]]
            last = state["i"] == len(path) - 1
            w.set_arm(q, not last, 0.0, None if last else w._servo_vel(state["prev"], q, 0.02))
            state["prev"] = q
            state["i"] += 1
            if last:
                w.stop_lift()
                self.active, self.going = {"name": name, "servo": servo}, None
                self.msg.setText(f"Đã tới tư thế {name}. Chờ tay đứng yên 2 giây, đo theo hình rồi gõ số.")
                if self.cur == name:  # ready to type at once
                    self.spin["up" if self.spin["up"].isEnabled() else "tool"].setFocus()

        self.msg.setText(f"Đang đi tới tư thế {name}…")
        w.side.target = None
        w.lift_timer = QTimer(w, interval=20, timeout=tick)
        w.lift_timer.setTimerType(Qt.PreciseTimer)
        w.lift_timer.start()

    # ---------- result ----------

    def _text(self, res):
        c = self.w.cal
        out = []
        if res.upright:
            for n, vn in zip(k.ARM, ("Vai", "Khuỷu", "Cổ tay J4")):
                out.append(f"<b>{vn}</b>: góc dựng đứng {c.upright[n]:.1f}° → {res.upright[n]:.1f}°, "
                           f"tỉ lệ {c.gain(n):.3f} → {res.scale[n]:.3f}")
            unit = {"up": ("① tay trên", "°"), "fore": ("② cẳng tay", "°"), "tool": ("③ đầu hút nghiêng", "°"),
                    "tip": ("vị trí cổ tay", " mm"), "h": ("④ độ cao", " mm")}
            out.append("<b>Sai số trung bình trước → sau:</b> " + " · ".join(
                f"{unit[kk][0]} {res.before[kk]:.1f} → {res.after[kk]:.1f}{unit[kk][1]}" for kk in unit if kk in res.after))
        if res.play is not None:
            out.append(f"<b>Độ rơ J4</b>: khoảng {res.play:.1f}°. " + (
                "Phần này hiệu chỉnh không bù được, nên siết hoặc thay bánh răng / servo." if res.play > 2 else "Chấp nhận được."))
        if res.redo:
            out.append("<b>Nên đo lại:</b> " + "; ".join(f"{n} ({why})" for n, why in res.redo.items()))
        return "<br>".join(out + [f"⚠ {m}" for m in res.msg])

    def calc(self):
        res = fitm.fit(self.w.cal, self.rows)
        self.redo = res.redo
        self.refresh()
        self.report.setText(self._text(res) + ("<br>Bấm \"Áp dụng\" nếu thấy hợp lý." if res.ok else "<br><b>Chưa áp dụng được.</b>"))
        return res

    def _snapshot(self):
        s = self.w.s
        return copy.deepcopy({kk: s.get(kk) for kk in ("upright", "scale", "trim", "wrist_cal", "heights", "z_min", "z_max", "pick")})

    def _load(self, d):
        """Put a set of calibration values into the running app, the settings and the board's home."""
        w, c = self.w, self.w.cal
        for name, own in (("upright", c.upright), ("scale", c.scale), ("trim", c.trim)):
            own.clear()
            own.update(d[name] or {})
            w.s[name] = own
        c.wrist_pts[:] = [list(p) for p in d["wrist_cal"]]
        w.s["wrist_cal"] = c.wrist_pts
        w.s["heights"] = list(d["heights"])
        for sb, v in zip(w.height_spins, d["heights"]):
            sb.blockSignals(True)
            sb.setValue(int(round(v)))
            sb.blockSignals(False)
        for sb, kk in ((w.z_min, "z_min"), (w.z_max, "z_max")):
            sb.blockSignals(True)
            sb.setValue(d[kk])
            sb.blockSignals(False)
            w.s[kk] = d[kk]
        if d.get("pick"):
            w.auto.s["points"] = copy.deepcopy(d["pick"]["points"])
            w.auto.spins["travel_z"].setValue(d["pick"]["travel_z"])
            w.auto.refresh()
        for i, n in enumerate(k.ARM):
            w.send(f"SETHOME {i} {c.upright[n]:.1f}")
        cfg.save_app(w.s)
        w.draw()
        w.draw_workspace()

    def _moved(self, old, new, d):
        """Heights and taught points were set by eye with the old, wrong heights: keep the real places."""
        pts = [p for o in ((d.get("pick") or {}).get("points") or {}).values() for p in o.values()]
        x0 = float(np.median([p["x"] for p in pts])) if pts else 150.0

        def z_of(z):
            m = fitm.move_point(old, new, x0, z)
            return None if m is None else m[1]

        shift = z_of(d["heights"][0])
        shift = 0.0 if shift is None else shift - d["heights"][0]
        for i, z in enumerate(d["heights"]):
            v = z_of(z)
            d["heights"][i] = int(round(z + shift if v is None else v))
        for kk in ("z_min", "z_max"):
            v = z_of(d[kk])
            d[kk] = round(d[kk] + shift if v is None else v, 0)
        if d.get("pick"):
            v = z_of(d["pick"]["travel_z"])
            d["pick"]["travel_z"] = round(d["pick"]["travel_z"] + shift if v is None else v, 0)
            for p in pts:
                m = fitm.move_point(old, new, p["x"], p["z"])
                if m is not None:
                    p["x"], p["z"] = round(m[0], 2), round(m[1], 2)
        return d

    def apply(self):
        w = self.w
        res = self.calc()
        if not res.ok or not w.ready():
            return
        if w.master.on or w.lift_timer is not None:
            self.msg.setText("Dừng tay máy và về điều khiển Xbox trước khi áp dụng.")
            return
        before = self._snapshot()
        new = k.Calib(res.upright, {}, w.cal.flip, res.wrist, res.scale)
        d = self._moved(w.cal, new, copy.deepcopy(before))
        d.update(upright=res.upright, scale=res.scale, trim={}, wrist_cal=res.wrist)
        extra = "\n• Có dòng nên đo lại: " + ", ".join(res.redo) if res.redo else ""
        if not w.confirm(
                "Áp dụng hiệu chỉnh mới cho vai, khuỷu và cổ tay?\n(Tay máy không chạy lúc bấm; hình trên app sẽ đổi theo góc thật.)\n\n"
                f"• Độ cao preset: {before['heights'][0]} / {before['heights'][1]} → {d['heights'][0]} / {d['heights'][1]} mm\n"
                f"• Vùng làm việc: {before['z_min']:g}…{before['z_max']:g} → {d['z_min']:g}…{d['z_max']:g} mm\n"
                f"• Điểm gắp / thả đã dạy được đổi số để vẫn ở đúng chỗ thật; bấm Thử lại từng điểm trước khi Chạy{extra}"):
            return
        w._pad_finish(send_final=False)
        w.s["calib_prev"] = before
        text = self._text(res)  # before _load(): it shows old -> new
        self._load(d)
        self.refresh()
        self.report.setText(text + "<br><b>Đã áp dụng.</b> Kiểm tra: đi lại 3–4 tư thế, đo ③ và ④. "
                            "Tệ hơn trước thì bấm Hoàn tác.")

    def undo(self):
        w = self.w
        prev = w.s.get("calib_prev")
        if not prev:
            self.msg.setText("Không có lần áp dụng nào để hoàn tác.")
            return
        if w.master.on or w.lift_timer is not None:
            self.msg.setText("Dừng tay máy và về điều khiển Xbox trước khi hoàn tác.")
            return
        w._pad_finish(send_final=False)
        self._load(prev)
        w.s.pop("calib_prev", None)
        cfg.save_app(w.s)
        self.refresh()
        self.report.setText("Đã trả toàn bộ hiệu chỉnh về như trước lần áp dụng.")
