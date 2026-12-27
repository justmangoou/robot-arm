"""Teach-and-replay pick and place.

The arm's servos have play, so the same command does not always land at the same spot when it
is reached in different ways (by hand with the gamepad, from below, from the side, fast or
slow). Replayed moves are always the same: the same path, the same speeds, and the last part
always straight down, slowly. The play then settles the same way every time, so a spot that was
right once stays right.

Each object has two taught points, where it is picked up (low tray) and where it is put
down (high tray). A point holds the base angle, tip reach and height, and the J5 angle.
Moves between points go up to a safe travel height first, travel across, then come straight
down (fast to `approach` mm above, then slowly), with the tool parallel to the floor all
the way.
"""
from __future__ import annotations

import math
import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import QDoubleSpinBox, QGridLayout, QWidget

from . import kinematics as k
from . import settings as cfg

OBJECTS = [("tru", "Trụ tròn"), ("vuong", "Hộp vuông"), ("luc", "Lục giác"), ("tam", "Tam giác"),
           ("trung", "Quả trứng")]
DEFAULTS = {"travel_z": 125.0, "approach": 15.0, "slow": 10.0, "hold_s": 0.8, "release_s": 0.8,
            "points": {}}
V_UP, V_DOWN, V_TRAVEL = 40.0, 40.0, 60.0  # mm/s, mean speeds of the faster legs
TICK = 0.02


class AutoPick:
    def __init__(self, win):
        self.w = win
        s = win.s.setdefault("pick", {})
        for key, v in DEFAULTS.items():
            s.setdefault(key, v if not isinstance(v, dict) else {})
        self.s = s
        self.timer = None
        self.actions = []
        self.path = []
        self.until = 0.0
        self.base_ready = 0.0
        self.j5_ready = 0.0
        self.j5_goal = None  # J5 still turning there in beats (suction on)
        self.pos = None  # planned (x, z) of the tip

    # ---------- UI ----------

    def card(self):
        from .main_window import Card, button, hrow, label  # noqa: PLC0415 (avoids an import cycle)
        w = self.w
        c = Card("Gắp tự động (dạy điểm rồi chạy lại)")
        c.add(label("Dạy: dùng tay cầm đưa đầu hút chạm vừa đúng mặt trên của vật, đúng hướng xoay J5, hạ "
                    "xuống bằng X ở bước cuối, rồi bấm Ghi. Làm cho điểm Lấy (khay thấp, vật đang nằm trong) và "
                    "điểm Thả (khay cao: vật chạm đáy lỗ). Thử = đi tới điểm đó theo đúng đường tự động rồi lên lại, "
                    "không bật bơm. Nút View (⧉) trên tay cầm hoặc Dừng tất cả: dừng ngay.", "note", wrap=True))
        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)
        self.info = {}
        for r, (key, name) in enumerate(OBJECTS):
            grid.addWidget(label(name), r, 0)
            col = 1
            for kind, lab in (("pick", "Lấy"), ("place", "Thả")):
                info = label("–", "note")
                info.setMinimumWidth(150)
                self.info[(key, kind)] = info
                rec = w._np(button(f"Ghi {lab}"))
                rec.clicked.connect(lambda _=False, a=key, b=kind: self.record(a, b))
                test = w._np(button("Thử"))
                test.clicked.connect(lambda _=False, a=key, b=kind: self.test(a, b))
                grid.addWidget(rec, r, col)
                grid.addWidget(info, r, col + 1)
                grid.addWidget(test, r, col + 2)
                col += 3
            run = w._np(button("Chạy"))
            run.clicked.connect(lambda _=False, a=key: self.run([a]))
            grid.addWidget(run, r, col)
        holder = QWidget()
        holder.setLayout(grid)
        c.add(holder)
        self.spins = {}
        row = []
        for key, lab, lo, hi, suf, dec in (("travel_z", "Độ cao đi ngang", 80, 220, " mm", 0),
                                          ("approach", "Hạ chậm đoạn cuối", 5, 40, " mm", 0),
                                          ("slow", "tốc độ", 3, 30, " mm/s", 0),
                                          ("hold_s", "Chờ hút", 0.2, 3, " s", 1),
                                          ("release_s", "Chờ nhả", 0.2, 3, " s", 1)):
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi)
            sb.setDecimals(dec)
            sb.setSuffix(suf)
            sb.setValue(float(self.s[key]))
            sb.valueChanged.connect(lambda v, kk=key: self._set(kk, v))
            self.spins[key] = sb
            row += [label(lab), sb, 6]
        c.add(hrow(*row[:9]))
        c.add(hrow(*row[9:]))
        run_all = w._np(button("▶ Chạy cả 5 vật", "primary"))
        run_all.clicked.connect(lambda: self.run([key for key, _ in OBJECTS]))
        stop = button("Dừng", "danger")
        stop.clicked.connect(w.stop_all)
        self.status = label("", "note")
        c.add(hrow(run_all, stop, self.status))
        self.refresh()
        return c

    def _set(self, key, v):
        self.s[key] = v
        cfg.save_app(self.w.s)

    def refresh(self):
        for key, _ in OBJECTS:
            for kind in ("pick", "place"):
                p = self.s["points"].get(key, {}).get(kind)
                self.info[(key, kind)].setText(
                    "–" if p is None else f"đế {p['b']:.1f}° · ra {p['x']:.0f} · cao {p['z']:.1f} · J5 {p['j5']:.0f}°")

    def say(self, text, bad=False):
        self.status.setText(text)
        self.w.ik(text, bad)

    # ---------- teaching ----------

    def record(self, key, kind):
        w = self.w
        if not w.ready() or "base" not in w.joints or "gripper" not in w.joints:
            return
        q = w.pose()
        x, z = k.chain(*q)[3]
        tool = k.tool_dir(q)
        name = dict(OBJECTS)[key]
        lab = "Lấy" if kind == "pick" else "Thả"
        extra = "" if abs(tool - 180) < 3 else f"\n\nChú ý: đầu hút đang nghiêng {tool - 180:+.1f}° (lúc chạy sẽ giữ song song)."
        if not w.confirm(f"Ghi điểm {lab} cho {name}:\nđế {w.angle_of('base'):.1f}°, tầm với {x:.1f} mm, cao {z:.1f} mm, "
                         f"J5 {w.angle_of('gripper'):.1f}°?{extra}"):
            return
        self.s["points"].setdefault(key, {})[kind] = {"b": round(w.angle_of("base"), 2), "x": round(x, 2),
                                                      "z": round(z, 2), "j5": round(w.angle_of("gripper"), 1)}
        cfg.save_app(w.s)
        self.refresh()
        self.say(f"Đã ghi điểm {lab} cho {name}")

    # ---------- planning ----------

    def _travel(self, p):
        zt = self.s["travel_z"]
        return [("base", p["b"]), ("j5", p["j5"]), ("line", p["x"], zt, V_TRAVEL), ("waitbase",)]

    def _down(self, p):
        a = self.s["approach"]
        return [("line", p["x"], p["z"] + a, V_DOWN), ("line", p["x"], p["z"], self.s["slow"])]

    def _up(self, p):
        a = self.s["approach"]
        return [("line", p["x"], p["z"] + a, self.s["slow"]), ("line", p["x"], self.s["travel_z"], V_UP)]

    def _start(self):
        """From wherever the arm is: straight up to the travel height first."""
        x, z = k.chain(*self.w.pose())[3]
        self.pos = (x, z)
        return [("line", x, max(z, self.s["travel_z"]), V_UP)] if z < self.s["travel_z"] - 0.5 else []

    def test(self, key, kind):
        p = self.s["points"].get(key, {}).get(kind)
        if p is None:
            self.say("Chưa ghi điểm này", True)
            return
        if not self.w.ready():
            return
        acts = self._start() + self._travel(p) + self._down(p) + [("sleep", 1.5)] + self._up(p)
        self._go(acts, f"Thử điểm {'Lấy' if kind == 'pick' else 'Thả'} · {dict(OBJECTS)[key]}")

    def run(self, keys):
        if not self.w.ready():
            return
        todo = [key for key in keys if {"pick", "place"} <= set(self.s["points"].get(key, {}))]
        if not todo:
            self.say("Chưa ghi đủ điểm Lấy và Thả cho vật nào", True)
            return
        acts = self._start()
        for key in todo:
            pts = self.s["points"][key]
            name = dict(OBJECTS)[key]
            acts += [("msg", f"{name}: tới chỗ lấy")] + self._travel(pts["pick"]) + self._down(pts["pick"])
            acts += [("pump", True), ("sleep", self.s["hold_s"]), ("msg", f"{name}: nhấc lên")] + self._up(pts["pick"])
            acts += [("msg", f"{name}: tới chỗ thả")] + self._travel(pts["place"]) + self._down(pts["place"])
            acts += [("pump", False), ("sleep", self.s["release_s"])] + self._up(pts["place"])
        skipped = [dict(OBJECTS)[key] for key in keys if key not in todo]
        self._go(acts + [("msg", "Xong" + (f" (bỏ qua, chưa ghi đủ điểm: {', '.join(skipped)})" if skipped else ""))],
                 f"Chạy {len(todo)} vật")

    # ---------- running ----------

    def _go(self, acts, title):
        w = self.w
        w.stop_lift()
        w._pad_finish(send_final=False)
        self.actions = list(acts)
        self.path = []
        self.until = 0.0
        self.q = w.pose()
        self.first = True
        self.say(title + "…")
        self.timer = QTimer(w, interval=int(TICK * 1000), timeout=self._tick)
        self.timer.setTimerType(Qt.PreciseTimer)
        w.lift_timer = self.timer  # the pad sees the arm as busy; Dừng / View stops it
        self.timer.start()

    def abort(self, why=None):
        if self.timer is not None:
            self.timer.stop()
            if self.w.lift_timer is self.timer:
                self.w.lift_timer = None
            self.timer = None
            for n in k.ARM:
                if n in self.w.joints:
                    self.w.joints[n].dragging = False
            self.say(why or "Đã dừng gắp tự động", why is not None)
        self.actions, self.path = [], []
        self.j5_goal = None

    def _tick(self):
        w = self.w
        if self.timer is None or w.lift_timer is not self.timer or not w.connected:
            return self.abort("Gắp tự động bị dừng" if self.timer is not None else None)
        if self.j5_goal is not None and time.monotonic() >= self.j5_next:  # holding a part: J5 in beats
            from .main_window import J5_BEAT  # noqa: PLC0415
            d = self.j5_goal - self.j5_pos
            self.j5_pos += max(-J5_BEAT, min(J5_BEAT, d))
            self.j5_next = time.monotonic() + self.j5_period
            w.send(f"S3 {self.j5_pos:.1f}")
            if abs(d) <= J5_BEAT:
                self.j5_goal = None
        if self.path:
            q = self.path.pop(0)
            last = not self.path
            w.set_arm(q, not last, 0.0, None if last else w._servo_vel(self.q, q, TICK))
            self.q = q
            return
        now = time.monotonic()
        while self.actions:
            a = self.actions[0]
            kind = a[0]
            if kind in ("sleep", "waitbase"):
                if self.until == 0.0:
                    self.until = now + a[1] if kind == "sleep" else max(self.base_ready, self.j5_ready) + 0.3
                if now < self.until:
                    return
                self.until = 0.0
                self.actions.pop(0)
                continue
            self.actions.pop(0)
            if kind == "msg":
                self.say(a[1])
            elif kind == "pump":
                w.send("U1" if a[1] else "U0")
            elif kind == "j5":
                # turns while the arm travels; the wait before going down covers it too
                from .main_window import J5_BEAT, J5_BEAT_SPEED, SERVO_LIMITS  # noqa: PLC0415
                vmax, amax = SERVO_LIMITS["gripper"]
                self.j5_goal = None
                d = abs(a[1] - w.angle_of("gripper"))
                if w.carrying:  # same small beats as with the pad
                    self.j5_goal, self.j5_pos, self.j5_next = a[1], w.angle_of("gripper"), now
                    self.j5_period = J5_BEAT / w.s["pad"].get("j5_carry_speed", J5_BEAT_SPEED)
                    self.j5_ready = now + (math.ceil(d / J5_BEAT) + 1) * (self.j5_period + 0.02) + 0.3
                    continue
                self.j5_ready = now + d / vmax + vmax / amax + 0.2
                w.send(f"S3 {a[1]:.1f}")
            elif kind == "base":
                d = abs(a[1] - w.angle_of("base"))
                v = max(10.0, float(w.base_speed.value()))
                if w.carrying:  # the board turns the base slower while the suction is on
                    from .main_window import CARRY_BASE  # noqa: PLC0415
                    v *= CARRY_BASE
                self.base_ready = now + d / v + 1.0 / 6.0
                w.send(f"B {a[1]:.2f}")
            elif kind == "line":
                path = self._line(a[1], a[2], a[3])
                if path is None:
                    return self.abort(f"Không đi được tới ({a[1]:.0f}, {a[2]:.0f}) mm mà giữ đầu hút song song "
                                      "(ngoài tầm với hoặc giới hạn khớp). Thử giảm Độ cao đi ngang hoặc dời khay lại gần đế.")
                self.path = path
                return
        msg = self.status.text()
        self.abort()
        self.say(msg or "Xong")

    def _line(self, x1, z1, v):
        """Tilts along a straight tip line from the planned position, cosine speed profile,
        tool parallel to the floor, slow enough for every servo (SERVO_LIMITS)."""
        from .main_window import CARRY_ARM, MIN_BEND, SERVO_LIMITS  # noqa: PLC0415
        w = self.w
        if w.carrying:
            v *= CARRY_ARM
        x0, z0 = self.pos
        phi = w.wanted_phi() if w.wanted_phi() is not None else 180.0
        bend = 1 if self.q[1] >= 0 else -1
        rng = w.ranges()
        r2 = list(rng)
        r2[1] = (max(rng[1][0], MIN_BEND), rng[1][1]) if bend > 0 else (rng[1][0], min(rng[1][1], -MIN_BEND))
        dist = math.hypot(x1 - x0, z1 - z0)
        T = max(0.3, 1.5 * dist / v)
        for _ in range(6):
            n = max(2, math.ceil(T / TICK))
            path = []
            for i in range(1, n + 1):
                f = (1 - math.cos(math.pi * i / n)) / 2
                q = k.ik_exact((x0 + (x1 - x0) * f, z0 + (z1 - z0) * f), phi, bend, r2)
                if q is None:
                    return None
                path.append(q)
            if self.first:  # the arm may not be exactly on the line yet: blend into it
                blend = min(15, n)
                for i in range(blend):
                    wgt = (i + 1) / blend
                    path[i] = [self.q[j] + (path[i][j] - self.q[j]) * wgt for j in range(3)]
            prev, worst = w.cal.servos(self.q), 0.0
            cap = 0.7 * (CARRY_ARM if w.carrying else 1.0)
            for q in path:
                sv = w.cal.servos(q)
                for i, nme in enumerate(k.ARM):
                    worst = max(worst, abs(sv[i] - prev[i]) / TICK / (cap * SERVO_LIMITS[nme][0]))
                prev = sv
            if worst <= 1.0:
                break
            T *= worst * 1.05
        self.first = False
        self.pos = (x1, z1)
        return path
