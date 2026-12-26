"""Master arm mode of the arm app (HANDOFF task 5): the big arm copies the master arm 1:1.

The board streams "A j1 j2 j3 j4 j5 sw vref" (raw ADS1115 counts, 50 per second) after MIMIC 1.
Each pot is filtered (master_filter.SpikeTracker) and turned into a joint angle with the home
calibration taken in tools/master_sim.py (settings.json "master": home_counts, home_deg, sign).

States:
  off       gamepad mode (nothing here runs)
  idle      master mode chosen, live readings shown, arm not following
  waiting   Start pressed: MIMIC 1 sent, waiting for the first readings
  approach  slow move (MASTER["approach"] deg/s, all joints arrive together) to the master's pose
  follow    following 1:1
  lost      no readings for MASTER["lost_s"] or "A ERR": arm stopped where it was, suction OFF

Motion: every joint has a planned position and speed that chase the master's angle within the
servo speed/acceleration limits (SERVO_LIMITS) and stop exactly on it. Servos get one streamed
"JS a:v b:v c:v d:v" per tick while anything moves; the base gets "B" targets a little ahead
(like the gamepad). A master standing still sends nothing.

No widgets here: main_window builds the card and reads the state.
"""
from __future__ import annotations

import math
import time

from . import kinematics as k
from . import settings as cfg
from .master_filter import (BASE_HOLD_DEG, BaseRatio, HOLD_DEG, SpikeTracker, SWITCH_OFF_V, SWITCH_ON_V, VOLT,
                            apply_map, channel_map, master_deg, switch_counts)

JOINTS = ("base", "shoulder", "elbow", "wrist", "gripper")  # = master J1..J5
SERVOS = ("shoulder", "elbow", "wrist", "gripper")          # order of S0..S3 in "JS"
NAMES = ["J1 đế", "J2 vai", "J3 khuỷu", "J4 cổ tay", "J5 xoay"]


class MasterMode:
    def __init__(self, win, params: dict, servo_limits: dict, carry_arm: float, carry_base: float):
        self.win = win
        self.p = params
        self.limits = servo_limits
        self.carry_arm = carry_arm
        self.carry_base = carry_base
        self.pots = [SpikeTracker(BASE_HOLD_DEG if i == 0 else HOLD_DEG) for i in range(5)]
        self.ratio = BaseRatio()
        self.state = "off"
        self.msg = ""
        self.bad = False          # msg is a problem (shown red)
        self.counts = [None] * 5  # filtered, J1..J5
        self.sw = None            # switch counts, high = suck
        self.last_ok = 0.0        # time of the last valid "A" line
        self.err = None           # last "A ERR ..." since Start
        self.t_wait = 0.0
        self.t_first = None       # first valid line after Start
        self.mdeg = None          # master angles (like home_deg)
        self.turned = None        # deg turned since home, per joint
        self.target = {}          # joint -> big arm target (servo deg / base deg), clamped
        self.c = {}               # planned position
        self.v = {}               # planned speed
        self.vmax = {}            # speed cap per joint for the current phase
        self.sent_still = set()   # joints whose last command already had speed 0
        self.last_base_send = 0.0
        self.suck = False         # switch state as last acted on
        self.sw_since = None      # time the switch first read a new position
        self.t_ref = 0.0          # enter / Start: the master gets lost_s from here to send its first line
        self.cut = False          # suction already switched off for the current loss
        # joints the master drives (the base and J5 can be left out while their pots are noisy)
        off = {"base": not params.get("j1", True), "gripper": not params.get("j5", True)}
        self._set_use(n for n in JOINTS if not off.get(n))
        self.hold = None          # while a pot is noisy: the spot every joint stops at (planner targets)
        self.noisy = []           # names of the joints that are noisy now
        self.now = 0.0
        self.t_catch = None       # end of the last whole-arm stop: servos limited to catch_up for catch_s
        self.base_hold = None     # base only: where it waits while just its own pot is noisy
        self.base_catch_up = False  # base is on its way back to the master after such a wait
        self.load()

    def _set_use(self, names):
        names = set(names)
        self.use = tuple(n for n in JOINTS if n in names)
        self.servos = tuple(n for n in SERVOS if n in names)

    def use_joint(self, name: str, on: bool) -> bool:
        """Let the master drive this joint or not. Refused (False) while the arm follows."""
        if self.moving or self.state == "waiting":
            return False
        self._set_use(set(self.use) | {name} if on else set(self.use) - {name})
        return True

    # ---------- calibration ----------

    def load(self):
        m = cfg.load().get("master") or {}
        self.home_counts = m.get("home_counts")
        self.home_deg = m.get("home_deg")
        self.sign = m.get("sign") or [1, 1, 1, 1, 1]
        self.cmap = channel_map(cfg.load())

    def has_home(self) -> bool:
        return bool(self.home_counts) and bool(self.home_deg)

    def record_home(self) -> str:
        """Master is in its home pose now: remember its pots (home angles stay as saved)."""
        if any(c is None for c in self.counts) or time.monotonic() - self.last_ok > self.p["lost_s"]:
            return "Chưa ghi được: chưa có số đo tay master."
        if self.state in ("approach", "follow"):
            return "Dừng bắt chước trước khi ghi home."
        s = cfg.load()
        m = s.get("master") or {}
        m["home_counts"] = [round(c, 1) for c in self.counts]
        if not m.get("home_deg"):
            m["home_deg"] = [0.0, -68.0, 107.0, 27.0, 90.0]  # stop pose (master_sim STOP_HOME_TILTS)
        s["master"] = m
        cfg.save(s)
        self.load()
        return "Đã ghi chiết áp ở tư thế home."

    # ---------- mode ----------

    @property
    def on(self) -> bool:
        return self.state != "off"

    @property
    def moving(self) -> bool:
        return self.state in ("approach", "follow")

    def enter(self):
        """Switch the app to master mode and try to start following."""
        if self.on:
            return
        self.load()
        for f in self.pots:
            f.reset()
        self.counts = [None] * 5
        self.state = "idle"
        self.t_ref = time.monotonic()
        self.cut = False
        self.win.send("MIMIC 1")
        self.start()

    def exit(self, send=True):
        """Back to gamepad mode."""
        if not self.on:
            return
        self.halt(send)
        if send:
            self.win.send("MIMIC 0")
        self.state = "off"
        self.set_msg("")

    def start(self):
        if not self.on or self.moving:
            return
        if not self.win.connected:
            return self.set_msg("Chưa kết nối board.", True)
        if not (self.win.arm_ready() and all(n in self.win.joints for n in self.use)):
            return self.set_msg("Chưa có thông tin khớp từ board (chờ một chút rồi bấm lại).", True)
        self.load()
        if not self.has_home():
            return self.set_msg("Chưa có home: đặt tay master ở tư thế home rồi bấm \"Ghi chiết áp\".", True)
        self.err = None
        self.hold = None
        self.base_hold, self.base_catch_up = None, False
        self.t_catch = None
        for f in self.pots:  # judge the pose on fresh readings only
            f.reset()
        self.counts = [None] * 5
        self.last_ok = 0.0
        self.t_first = None
        self.win.send("MIMIC 1")
        self.state = "waiting"
        self.t_wait = self.t_ref = time.monotonic()
        self.set_msg("Đang chờ số đo tay master…")

    def stop(self, why="Đã dừng bắt chước."):
        """Stop following, stay in master mode (readings still shown)."""
        if not self.on:
            return
        self.halt()
        self.state = "idle"
        self.set_msg(why)

    def halt(self, send=True):
        """Arm stops where it is. Suction untouched."""
        was = self.moving
        for n in JOINTS:
            j = self.win.joints.get(n)
            if j is not None:
                j.dragging = False
                j.pending = None
                j.preview = None
        self.hold = None
        if was and send:
            self.win.send("X")   # base + servos stop; suction stays as it is
            self.win.send("P")   # show where the arm really is
        self.c, self.v = {}, {}

    def lose_port(self):
        """Serial port gone: nothing can be sent. Stay on the master page; Start again later."""
        if self.moving or self.state == "waiting":
            self.halt(send=False)
            self.state = "lost"
            self.set_msg("Mất cổng COM: tay máy dừng (board khởi động lại khi cắm lại). Bấm \"Bắt đầu\" để chạy lại.",
                         True)

    def set_msg(self, text, bad=False):
        self.msg, self.bad = text, bad

    # ---------- board lines ----------

    def feed(self, line: str, now: float | None = None):
        """An "A ..." line from the board."""
        now = time.monotonic() if now is None else now
        if line.startswith("A ERR"):
            self.err = line
            return
        if line.startswith("A ADDR"):
            return
        try:
            vals = [int(x) for x in line.split()[1:8]]
        except ValueError:
            return
        if len(vals) < 7:
            return
        vals = self.ratio.apply(apply_map(vals, self.cmap), now)  # base: ratiometric
        self.counts = [f.feed(v, now) for f, v in zip(self.pots, vals)]
        if all(c is not None for c in self.counts) and min(vals[:5]) >= 0:
            self.sw = switch_counts(vals[5])  # -1 also means "failed", but then J4 (same module) fails too
            self.last_ok = now

    # ---------- control loop (main_window calls this every 20 ms) ----------

    def tick(self, now: float | None = None, dt: float = 0.02):
        now = time.monotonic() if now is None else now
        if not self.on:
            return
        self.now = now
        self._angles()
        fresh = now - self.last_ok < self.p["lost_s"]
        self._cut_suction(now, fresh)
        if self.state == "waiting":
            if fresh:
                if self.t_first is None:
                    self.t_first = now
                noisy = [NAMES[JOINTS.index(n)] for n in self.use if self.pots[JOINTS.index(n)].noisy]
                if now - self.t_first >= self.p["settle_s"] and not noisy:  # filter settled on the real pose
                    self._begin()
                elif now - self.t_first > self.p["noisy_wait_s"]:
                    self.state = "idle"
                    self.set_msg(f"Chưa bắt đầu: {', '.join(noisy)} đang nhiễu, không biết góc thật. Xoay nhẹ khớp đó "
                                 "qua chỗ khác rồi về home, bấm lại \"Bắt đầu\".", True)
                return
            self.t_first = None
            if now - self.t_wait > self.p["start_wait_s"]:
                self.state = "idle"
                self.set_msg("Không có số đo tay master (kiểm tra cáp / I2C). Chưa di chuyển.", True)
            return
        if not self.moving:
            return
        if not fresh or self.err:
            why = self.err or "mất số đo tay master"
            self.halt()
            self.state = "lost"
            return self.set_msg(f"MẤT TÍN HIỆU ({why}): tay máy đã dừng, đã tắt hút. Bấm \"Bắt đầu\" để chạy lại.",
                                True)
        self._switch(now)
        if not self._noise_hold(now):
            return
        self._step(dt, now)
        if self.state == "approach" and self.hold is None and self.base_hold is None and all(abs(self.target[n] - self.c[n]) <= self.p["arrive"] and self.v[n] == 0
                                            for n in self.use):
            self.state = "follow"
            self._caps()
            self.set_msg("Đang bám tay master 1:1.")

    def _cut_suction(self, now, fresh):
        """No signal from the master (no lines, a dead channel, "A ERR": master unplugged or unpowered):
        switch the suction off, once per loss, whatever the state. The master gets lost_s after
        enter / Start before it counts as lost."""
        lost = self.err is not None or now - max(self.last_ok, self.t_ref) >= self.p["lost_s"]
        if not lost:
            self.cut = False
            return
        if self.cut:
            return
        self.cut = True
        self.suck = False
        self.sw_since = None
        if self.win.carrying:
            self.win.send("U0")

    def _noise_hold(self, now) -> bool:
        """A noisy pot: every joint brakes (within its limits) and stands still until all pots are
        clean again; then it goes on to the master's pose like a normal follow. The base pot is
        different (worn, noisy most of the time; Vinh 25/12 wants it used): it stops the base only.
        Noisy = SpikeTracker cannot tell the angle; spikes it sees through do not stop anything.
        A joint that comes back jump_stop away from where it was (loose wire: J4 turned 90 deg on
        25/12) ends the following: False = stopped, nothing to do any more this tick."""
        self.noisy = [n for i, n in enumerate(JOINTS) if n in self.use and self.pots[i].noisy]
        others = [n for n in self.noisy if n != "base"]
        if "base" in self.noisy:
            if self.base_hold is None:
                self.base_hold = self.win.joints["base"].clamp(self._stop_at("base"))
                if not others:
                    self.set_msg(f"NHIỄU ở {NAMES[0]} ({self.pots[0].why}): chỉ đế đứng chờ, các khớp khác vẫn bám.", True)
            self.target["base"] = self.base_hold
            self.base_catch_up = True
        elif self.base_hold is not None:
            self.base_hold = None
            if not others:
                self.set_msg("Đế hết nhiễu: đi tiếp.")
        if others:
            if self.hold is None:  # where each joint can stop from its present speed
                self.hold = {n: self._stop_at(n) for n in self.use}
                self.hold = {n: self.win.joints[n].clamp(d) for n, d in self.hold.items()}
            self.target = dict(self.hold)
            whys = ", ".join(f"{NAMES[JOINTS.index(n)]} ({self.pots[JOINTS.index(n)].why})" for n in self.noisy)
            self.set_msg(f"NHIỄU ở {whys}: tay máy đứng yên, chờ ổn định rồi đi tiếp.", True)
        elif self.hold is not None:
            far = [f"{NAMES[JOINTS.index(n)]} {self.target[n] - self.hold[n]:+.0f}°" for n in self.servos
                   if abs(self.target[n] - self.hold[n]) > self.p["jump_stop"]]
            if far and self.state == "follow":
                self.stop()
                self.set_msg("Số đo nhảy hẳn sang chỗ khác (" + ", ".join(far) + "): đã dừng bắt chước. Kiểm tra dây "
                             "khớp đó, đưa tay master về home rồi bấm \"Bắt đầu\".", True)
                return False
            self.hold = None
            self.t_catch = now
            self.set_msg("Hết nhiễu: đi tiếp." if self.state == "follow" else "Hết nhiễu: đang đi tới tư thế tay master…")
        return True

    def _stop_at(self, n):
        return self.c[n] + self.v[n] * abs(self.v[n]) / (2 * self._acc(n))

    def _angles(self):
        if not self.has_home() or any(c is None for c in self.counts):
            self.mdeg = self.turned = None
            self.target = {}
            return
        self.mdeg, self.turned = master_deg(self.counts, self.home_counts, self.home_deg, self.sign)
        sv = self.win.cal.servos(self.mdeg[1:4])
        want = {"base": self.mdeg[0], "shoulder": sv[0], "elbow": sv[1], "wrist": sv[2], "gripper": self.mdeg[4]}
        tg = {}
        for n, d in want.items():
            if n not in self.use:
                continue
            j = self.win.joints.get(n)
            tg[n] = j.clamp(d) if j is not None else d
        self.target = tg

    def switch_volts(self):
        return None if self.sw is None else self.sw * VOLT

    def _begin(self):
        """First readings after Start: check, then the slow approach."""
        v = self.switch_volts()
        if v is not None and v > SWITCH_ON_V:
            self.state = "idle"
            return self.set_msg("Gạt công tắc về NHẢ trước.", True)
        if self.turned is None:
            self.state = "idle"
            return self.set_msg("Chưa có số đo đủ 5 khớp.", True)
        far = [f"{NAMES[i]} {t:+.0f}°" for i, t in enumerate(self.turned)
               if JOINTS[i] in self.use and abs(t) > self.p["home_tol"]]
        if far:
            self.state = "idle"
            return self.set_msg("Đưa tay master về tư thế home (lệch: " + ", ".join(far) + ").", True)
        self.suck = False
        self.sw_since = None
        self.c = {n: self.win.angle_of(n) for n in self.use}
        self.v = dict.fromkeys(self.use, 0.0)
        self.sent_still = set()
        far_d = max(abs(self.target[n] - self.c[n]) for n in self.use)
        for n in self.use:  # every joint arrives at the same time
            share = abs(self.target[n] - self.c[n]) / far_d if far_d > 0 else 1.0
            self.vmax[n] = max(1.0, self.p["approach"] * share)
        for n in self.use:
            self.win.joints[n].dragging = True
        self.state = "approach"
        self.set_msg("Đang đi chậm tới tư thế tay master…")

    def _caps(self):
        carry = self.win.carrying
        for n in self.servos:
            self.vmax[n] = self.limits[n][0] * self.p["vel"] * (self.carry_arm if carry else 1.0)
        if self.t_catch is not None:  # just after a stop: no sudden swing to where the master is now
            if self.now - self.t_catch > self.p["catch_s"]:
                self.t_catch = None
            for n in self.servos:
                self.vmax[n] = min(self.vmax[n], self.p["catch_up"])
        base = self.win.base_speed.value() if hasattr(self.win, "base_speed") else 60.0
        self.vmax["base"] = base * self.p["base_vel"] * (self.carry_base if carry else 1.0)
        if self.base_catch_up:  # the rest of the arm kept moving meanwhile: no sudden swing
            self.vmax["base"] = min(self.vmax["base"], self.p["base_catch_up"])
            if self.base_hold is None and "base" in self.target and abs(self.target["base"] - self.c["base"]) < 1.0:
                self.base_catch_up = False

    def _acc(self, n):
        return self.p["base_acc"] if n == "base" else self.limits[n][1] * self.p["vel"]

    def _step(self, dt, now):
        if self.state == "follow":
            self._caps()  # carrying may have changed
        moved = set()
        for n in self.use:
            c, v, t = self.c[n], self.v[n], self.target[n]
            err = t - c
            if abs(err) < 0.01 and abs(v) < 2.0:
                if c != t or v != 0:
                    moved.add(n)
                self.c[n], self.v[n] = t, 0.0
                continue
            a = self._acc(n)
            want = math.copysign(min(self.vmax[n], math.sqrt(2 * a * abs(err))), err)
            v += max(-a * dt, min(a * dt, want - v))
            c += v * dt
            if (t - c) * err <= 0:  # passed it: stop on it
                c, v = t, 0.0
            self.c[n], self.v[n] = c, v
            moved.add(n)
        self._send(moved, now)

    def _send(self, moved, now):
        win = self.win
        # servos: one streamed line while any moves; a last one with speed 0 when they stop
        servo_moved = [n for n in self.servos if n in moved or n not in self.sent_still]
        if servo_moved:
            parts = []
            for n in SERVOS:
                if n not in self.servos:  # not driven by the master: leave it where it is
                    parts.append("*")
                    continue
                d = round(self.c[n], 2)
                parts.append(f"{d:.2f}:{self.v[n]:.1f}")
                win.joints[n].deg = d
                if self.v[n] == 0:
                    self.sent_still.add(n)
                else:
                    self.sent_still.discard(n)
            while parts[-1] == "*":
                parts.pop()
            win.send("JS " + " ".join(parts))
        # base: targets a little ahead while it turns, the exact spot when it stops
        j = win.joints["base"]
        if "base" in self.use and ("base" in moved or "base" not in self.sent_still):
            if self.v["base"] == 0:
                win.send(j.cmd(round(self.c["base"], 1)))
                self.sent_still.add("base")
                self.last_base_send = now
            elif now - self.last_base_send >= self.p["base_send"]:
                ahead = self.c["base"] + self.v["base"] * self.p["base_lead"]
                t = self.target["base"]
                ahead = min(ahead, t) if self.v["base"] > 0 else max(ahead, t)  # never past the master
                win.send(j.cmd(round(j.clamp(ahead), 1)))
                self.sent_still.discard("base")
                self.last_base_send = now

    def _switch(self, now):
        """Suction from the switch (after switch_counts): > SWITCH_ON_V suck, < SWITCH_OFF_V release, else keep; debounced."""
        v = self.switch_volts()
        if v is None:
            return
        want = True if v > SWITCH_ON_V else False if v < SWITCH_OFF_V else self.suck
        if want == self.suck:
            self.sw_since = None
            return
        if self.sw_since is None:
            self.sw_since = now
        if now - self.sw_since >= self.p["switch_s"]:
            self.suck = want
            self.sw_since = None
            self.win.send("U1" if want else "U0")
