"""Robot arm control window (PySide6) with Xbox controller support.
Talks to the board directly over USB serial (no bridge needed)."""
from __future__ import annotations

import math
import re
import sys
import time
from dataclasses import dataclass, field

from PySide6.QtCore import QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QIcon
from shiboken6 import isValid
from PySide6.QtWidgets import (QAbstractSpinBox, QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFrame,
                               QGridLayout, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
                               QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QSlider,
                               QSpinBox, QToolButton, QVBoxLayout, QWidget)

from . import gamepad as gp
from .autopick import AutoPick
from . import kinematics as k
from . import settings as cfg
from . import theme
from .link import Link
from .calib_meas import CalibMeasure
from .master_mode import JOINTS as MASTER_JOINTS, MasterMode
from .views import SideView, TopView

SEND_INTERVAL = 0.080   # s: while dragging, at most one command this often
# Carrying (suction on): share of the normal speed. Same as kCarryBaseSpeed / kCarryServoSpeed
# in include/config.h, which the board applies to its own moves.
CARRY_BASE = 0.5   # base: half speed
CARRY_ARM = 0.9    # arm (tip, lift, auto-run lines): 10 % slower
PAD_HZ = 50             # gamepad control loop
PAD_SEND = 0.015        # s: gamepad stream: every tick (50 Hz), so the board sees a steady speed
PAD_BASE_SEND = 0.050   # s: base targets from the gamepad (20 Hz)
PAD_BASE_LEAD = 0.15    # s: base target sent this far ahead (> its braking time, so no mid-turn braking)
PAD_SMOOTH = 0.10       # s: speeds ease in (pushing a stick)
PAD_BRAKE = 0.035       # s: and ease out faster (coast after letting go = speed x this): a nudge stays small
PAD_EXPO = 0.65         # arm stick curve: 0 = linear, 1 = cubic. High = fine, slow moves near the centre
PAD_STILL = {"x": 1.0, "z": 1.0, "b": 0.5, "j5": 0.5, "phi": 0.5, "w": 0.5}  # below this a released axis stops
LIFT_STEP_MM, LIFT_STEP_MS = 2.0, 100
PAD_LEVELS = [("chậm", 0.35), ("vừa", 0.65), ("nhanh", 1.0)]
PAD_TURN = 15.0         # deg/s: how fast the pad turns a leaned tool back to the chosen direction
                        # (gently, while the tip already moves: no wrist flick at the start)
PAD_JOINT_SPEED = 60.0  # deg/s: most any joint may be asked to move from the pad (servos: 30-60)
PAD_LINE_TOL = 0.5      # mm: a pad step must land this close to the straight line or it is not taken
PAD_TOOL_SPEED = 45.0   # deg/s: right stick up/down turns the tool in free mode (RT)
MIN_BEND = 10.0         # deg: J3 always keeps at least this bend under the pad (no dead point)
LIFT_TOP_SPEED = 40.0   # mm/s: mean speed of the Y button's lift to the top
CAL_NEAR = 8.0          # deg of forearm direction: calibrating this close to a saved pose updates it
PAD_LIFT_UP, PAD_LIFT_DOWN = 30.0, 20.0  # mm/s: Y held goes up, X held comes down (slow and smooth)
PAD_LIFT_IN, PAD_LIFT_OUT = 0.15, 0.06    # s: Y/X speed eases in and out through two such stages (S-curve)
# LT held: fixed slow speeds (tip mm/s, base/J5/tool deg/s, Y/X mm/s)
PAD_WRIST_SPEED = 60.0  # deg/s: RT wrist mode, left stick left/right
PAD_SLOW = {"wrist": 10.0, "tip": 15.0, "base": 8.0, "j5": 10.0, "phi": 10.0, "lift_up": 10.0, "lift_down": 8.0}
PAD_HOP_SPEED = 80.0      # mm/s: the slow-mode in/out lift (hop_mm) is done this fast
DROP_MARGIN = 0.4         # RT drop: share of each servo's top speed/acceleration it may use
DROP_WRIST_LAG = 0        # RT drop: the wrist follows this many 20 ms ticks behind shoulder/elbow
PAD_DROP = 18.0           # mm: RT drops the tip straight down this much, at the pad tip speed
HEIGHT_OVER = 4.0         # mm: a height preset reached from below goes this much higher first
HEIGHT_SPEED = 30.0       # mm/s: mean speed of a height-preset move
SAFE_SPEED = 25.0       # deg/s: joint speed of the safe fold (LB + RB + D-pad right)
PAD_TRIM_SPEED = 2.0    # deg/s: D-pad up/down held turns the tool to calibrate it
PAD_TRIM_TAP = 0.1      # deg: one tap of D-pad up/down
PAD_TRIM_REPEAT = 0.3   # s: held this long, the tool keeps turning at PAD_TRIM_SPEED
# The board's servo limits (include/config.h, kServoCfg): max speed deg/s, acceleration deg/s^2
SERVO_LIMITS = {"shoulder": (60.0, 120.0), "elbow": (80.0, 160.0), "wrist": (90.0, 150.0), "gripper": (90.0, 400.0)}  # = config.h
SYNC_VEL, SYNC_ACC = 0.8, 0.8  # the pad asks at most this share of them, leaving room to correct
PAD_SOFT_MARGIN = 0.3   # mm: the pad brakes to a stop this far before a reach / height limit
PAD_SOFT_ACC = 0.6      # that braking uses this share of the joints' deceleration (the limiter keeps up)
PAD_WRIST_LAG_MS = 60    # default of settings pad.wrist_lag_ms (left stick wrist delay)
# J5 while the suction is on turns in small beats: J5_BEAT deg, a rest, the next one. The pump pulls the
# shared 5.5 V supply down; a rest between short moves lets it recover (one long turn made J5 jerk).
J5_BEAT = 3.0           # deg per beat (also what one tap turns)
J5_BEAT_FINE = 1.0      # deg per beat with LT held
J5_BEAT_SPEED = 12      # deg/s on average: default of settings pad.j5_carry_speed (3..14: a beat takes ~0.2 s)
SYNC_STEP = 0.9         # and at most this share of PAD_JOINT_SPEED, so a pad step never hits that cap
# Master arm mode (tools/armapp/master_mode.py, HANDOFF task 5)
MASTER = {
    "lost_s": 0.3,          # s without a valid "A" line (or an "A ERR"): stop where it is
    "start_wait_s": 1.0,    # s to wait for the first "A" line after MIMIC 1
    "noisy_wait_s": 3.0,    # s to wait at Start for a noisy pot before giving up
    "settle_s": 0.3,        # s of readings before the start pose is judged (filter settled)
    "home_tol": 10.0,       # deg: every master joint this close to its home pose to start
    "approach": 20.0,       # deg/s: slow first move to the master's pose (all joints arrive together)
    "arrive": 0.5,          # deg: approach done when every joint is this close
    "vel": 0.8,             # share of SERVO_LIMITS speed/acceleration used while following
    "base_vel": 0.8,        # share of the base speed (BSPEED) used while following
    "base_acc": 240.0,      # deg/s^2: base acceleration the app plans with
    "base_send": PAD_BASE_SEND,  # s: base targets at most this often
    "base_lead": PAD_BASE_LEAD,  # s: base target this far ahead of the planned position
    "switch_s": 0.05,       # s: switch must stay in its new position this long (debounce)
    "j1": True,             # master's base pot drives the base when the app opens (checkbox on the master card).
                            # That pot is worn (25/12): its noise stops the base only. Off = pad's right stick
    "base_catch_up": 40.0,  # deg/s: base speed cap on its way back to the master after such a stop
    "j5": False,            # use the master's J5 pot (False: too noisy, Vinh 23/12; big arm J5 stays put)
    # Spikes are filtered by master_filter.SpikeTracker (constants SPIKE_*). When it cannot tell the angle,
    # the whole arm stops until it can (J1: the base only).
    "catch_up": 60.0,       # deg/s: servo speed cap for catch_s after such a stop
    "catch_s": 1.0,
    "jump_stop": 40.0,      # deg: a joint that comes back this far away = loose wire: stop following
}

RE = {
    "help": re.compile(r"^S(\d) <deg>\s+(\S+) (-?[\d.]+) to (-?[\d.]+)"),
    "base": re.compile(r"^B <deg>\s+base (-?[\d.]+) to (-?[\d.]+)"),
    "status": re.compile(r"^S(\d) +(\S+) +(-?[\d.]+)( off)?"),
    "move": re.compile(r"^(\S+) \(GPIO\d+\) -> (-?[\d.]+)"),
    "group": re.compile(r"^joints ->((?: -?[\d.]+)+)"),
    "baseAt": re.compile(r"^base\s+(?:->|at)?\s*(-?[\d.]+)"),
    "pump": re.compile(r"^suction\s+(on|off)"),
    "home": re.compile(r"^home (\S+) = (-?[\d.]+)"),
    "reach": re.compile(r"^reach (\S+) = (-?[\d.]+)"),
    "zero": re.compile(r"^zero saved"),
    "speed": re.compile(r"^base speed ([\d.]+) deg/s"),
    "db": re.compile(r"^deadband ([\d. ]+) deg"),
    "scale": re.compile(r"^base scale ([\d.]+) \(([\d.]+) steps/deg\)"),
    "ready": re.compile(r"^Robot arm ready"),
}


@dataclass
class Joint:
    key: str      # "S0".."S3" or "B"
    name: str
    lo: float
    hi: float
    deg: float | None = None
    off: bool = False
    preview: float | None = None
    pending: float | None = None
    last_sent: float = 0.0
    dragging: bool = False
    row: object = None

    def cmd(self, d: float) -> str:
        return f"B {d:.1f}" if self.key == "B" else f"{self.key} {d:.1f}"

    def clamp(self, d: float) -> float:
        return min(max(d, self.lo), self.hi)


# ---- Small widget helpers ----

def label(text="", obj=None, wrap=False):
    w = QLabel(text)
    if obj:
        w.setObjectName(obj)
    w.setWordWrap(wrap)
    return w


def button(text, kind=None, tip=None):
    b = QPushButton(text)
    if kind:
        b.setProperty("kind", kind)
    if tip:
        b.setToolTip(tip)
    b.setCursor(Qt.PointingHandCursor)
    return b


def hrow(*widgets, stretch=True, spacing=8):
    w = QWidget()
    lay = QHBoxLayout(w)
    lay.setContentsMargins(0, 0, 0, 0)
    lay.setSpacing(spacing)
    for x in widgets:
        if isinstance(x, int):
            lay.addSpacing(x)
        else:
            lay.addWidget(x)
    if stretch:
        lay.addStretch(1)
    return w


def set_on(btn: QPushButton, on: bool):
    btn.setProperty("on", "true" if on else "false")
    btn.style().unpolish(btn)
    btn.style().polish(btn)


def set_obj(w: QWidget, name: str):
    if w.objectName() != name:
        w.setObjectName(name)
        w.style().unpolish(w)
        w.style().polish(w)
        w.updateGeometry()  # bold text is wider: let the layout re-measure


class NoWheel(QObject):
    """Scrolling the page with the mouse wheel must not change a box the pointer passes over
    (it once switched the tool direction to "free" by accident): wheel only when focused."""

    def eventFilter(self, obj, ev):
        if ev.type() == QEvent.Wheel and not obj.hasFocus():
            ev.ignore()
            return True
        return False


class Card(QFrame):
    def __init__(self, title: str, note: str = ""):
        super().__init__()
        self.setObjectName("card")
        self.lay = QVBoxLayout(self)
        self.lay.setContentsMargins(14, 12, 14, 12)
        self.lay.setSpacing(8)
        head = label(title.upper(), "h2")
        if note:
            self.lay.addWidget(hrow(head, label(note, "note")))
        else:
            self.lay.addWidget(head)

    def add(self, w):
        self.lay.addWidget(w)
        return w


class Collapsible(QWidget):
    def __init__(self, title: str):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 4, 0, 0)
        lay.setSpacing(6)
        self.btn = QToolButton()
        self.btn.setText(title)
        self.btn.setCheckable(True)
        self.btn.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.btn.setArrowType(Qt.RightArrow)
        self.btn.setCursor(Qt.PointingHandCursor)
        self.body = QWidget()
        self.inner = QVBoxLayout(self.body)
        self.inner.setContentsMargins(0, 0, 0, 0)
        self.inner.setSpacing(6)
        self.body.hide()
        self.btn.toggled.connect(self._toggle)
        lay.addWidget(self.btn)
        lay.addWidget(self.body)

    def _toggle(self, on):
        self.btn.setArrowType(Qt.DownArrow if on else Qt.RightArrow)
        self.body.setVisible(on)

    def set_title(self, text):
        self.btn.setText(text)


class JointRow(QWidget):
    """name | − | slider (0.1 deg steps) | + | value box (type, Enter)"""

    def __init__(self, win: "MainWindow", j: Joint):
        super().__init__()
        self.win, self.j = win, j
        grid = QGridLayout(self)
        grid.setContentsMargins(0, 4, 0, 4)
        grid.setHorizontalSpacing(8)
        name = QWidget()
        nl = QVBoxLayout(name)
        nl.setContentsMargins(0, 0, 0, 0)
        nl.setSpacing(0)
        t = label(f"{j.key} {j.name}")
        t.setStyleSheet("font-weight:600")
        nl.addWidget(t)
        nl.addWidget(label(f"{j.lo:g} → {j.hi:g}°", "lim"))
        name.setFixedWidth(120)
        self.minus = button("−", tip="-0,5°")
        self.plus = button("+", tip="+0,5°")
        for b in (self.minus, self.plus):
            b.setObjectName("nudge")
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(int(round(j.lo * 10)), int(round(j.hi * 10)))
        self.slider.setSingleStep(1)
        self.slider.setPageStep(10)
        self.val = QLineEdit()
        self.val.setObjectName("valOff")
        self.val.setFixedWidth(76)
        self.val.setAlignment(Qt.AlignRight)
        self.val.setToolTip("Gõ góc rồi Enter")
        grid.addWidget(name, 0, 0)
        grid.addWidget(self.minus, 0, 1)
        grid.addWidget(self.slider, 0, 2)
        grid.addWidget(self.plus, 0, 3)
        grid.addWidget(self.val, 0, 4)
        grid.setColumnStretch(2, 1)
        start = j.deg if j.deg is not None else (j.lo + j.hi) / 2
        self.set_slider(start)
        if j.deg is not None:
            self.val.setText(f"{j.deg:.1f}")
            set_obj(self.val, "valOff" if j.off else "val")
        self.slider.sliderPressed.connect(self._pressed)
        self.slider.sliderReleased.connect(self._released)
        self.slider.valueChanged.connect(lambda v: win.on_slide(j, v / 10))
        self.val.returnPressed.connect(self._typed)
        self.minus.clicked.connect(lambda: win.nudge(j, -0.5))
        self.plus.clicked.connect(lambda: win.nudge(j, 0.5))

    def set_slider(self, d):
        self.slider.blockSignals(True)
        self.slider.setValue(int(round(d * 10)))
        self.slider.blockSignals(False)

    def _pressed(self):
        self.j.dragging = True

    def _released(self):
        self.j.dragging = False
        self.win.flush(self.j)

    def _typed(self):
        raw = self.val.text().strip().replace(",", ".")
        try:
            num = float(raw)
        except ValueError:
            self.val.setStyleSheet("border-color: " + theme.tokens()["warn"])
            return
        self.val.setStyleSheet("")
        self.win.typed(self.j, num)
        self.val.selectAll()

    def enable(self, on: bool):
        for w in (self.minus, self.plus):
            w.setEnabled(on)


# ---- Main window ----

class MainWindow(QMainWindow):
    def __init__(self, port_name=None, use_link=True):
        super().__init__()
        self.setWindowTitle("Điều khiển tay máy")
        self.resize(1440, 980)
        self.s = cfg.load()
        k.L4 = float(self.s.get("tool_len", k.L4))  # gripper length is a setting, not code
        self.s.setdefault("wrist_cal", [])
        self.cal = k.Calib(self.s["upright"], self.s["trim"], self.s["flip"], self.s["wrist_cal"], self.s["scale"])
        self.joints: dict[str, Joint] = {}
        self.connected = False
        self.arm_pending = None
        self.arm_stream = False
        self.arm_last = 0.0
        self.drag_mode = None     # (idx, phi) while dragging a handle
        self.lift_timer = None
        self.last_speed_sent = None
        self.pad = gp.Gamepad()
        self.pad_source = self.pad.read  # replaced in tests
        self.pad_state = gp.PadState()
        self.pad_level = len(PAD_LEVELS) - 1  # fast; LT slows down for fine moves
        self.pad_arm = None       # dict while the stick moves the tip
        self.pad_base = None      # base target while the stick turns the base
        self.pad_j5 = None
        self.pad_j5_v = 0.0
        self.pad_j5_goal = None  # where the beat under way ends (suction on)
        self.pad_j5_beat = 0.0   # when the next beat may start
        self.pad_trim_block = False  # see _pad_tick
        self.carrying = False  # suction on (from the board's "suction on/off" reply)
        self.pad_last_send = 0.0
        self.pad_v = {"x": 0.0, "z": 0.0, "b": 0.0, "j5": 0.0, "phi": 0.0, "w": 0.0}  # eased stick speeds
        self.pad_trim = None    # right stick up/down in parallel mode: live wrist calibration
        self.trim_save = QTimer(self, singleShot=True, interval=800, timeout=self._trim_saved)
        self.pad_free = False   # RT toggles: False = tool kept parallel to the floor
        self.pad_rt_was = False
        self.at_home = False      # LB + RB + D-pad left sent the arm Home: stick down then goes to the safe pose
        self.pad_lifting = False  # Y/X lift running (or easing out)
        self.pad_lv = 0.0         # first easing stage of the Y/X lift speed
        self.pad_wrist = False  # RT toggles: left stick left/right turns only the wrist
        self.pad_wservo = None  # wrist servo angle while the pad turns it
        self.arm_vel = None
        self.pad_t = time.monotonic()
        self.needs_port: list[QWidget] = []
        self.master = MasterMode(self, MASTER, SERVO_LIMITS, CARRY_ARM, CARRY_BASE)
        self.master_t = time.monotonic()
        self.master_ui_t = 0.0

        self._build()
        self.setStyleSheet(theme.stylesheet())
        QApplication.styleHints().colorSchemeChanged.connect(self._retheme)

        self.flush_timer = QTimer(self, interval=40, timeout=self._flush_tick)
        self.flush_timer.start()
        self.pad_timer = QTimer(self, interval=int(1000 / PAD_HZ), timeout=self._pad_tick)
        self.pad_timer.setTimerType(Qt.PreciseTimer)
        self.pad_timer.start()
        self.master_timer = QTimer(self, interval=20, timeout=self._master_tick)
        self.master_timer.setTimerType(Qt.PreciseTimer)
        self.master_timer.start()
        self.set_connected("", "Đang tìm board…")
        self.link = None
        if use_link:
            self.link = Link(port_name)
            self.link.line.connect(self.on_line)
            self.link.port.connect(self.set_connected)
        self.draw()

    # ---------- layout ----------

    def _build(self):
        # header (always shown); the master section sits at the top of the same page, hidden until master mode is on
        central = QWidget()
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        self.status = label("Chưa kết nối", "status")
        self.pad_label = label("Tay cầm: chưa thấy", "status")
        self.pad_label.setMinimumWidth(170)  # text turns bold when connected
        self.status.setMinimumWidth(160)
        self.status.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.mode_btn = self._np(button("Bật TAY MASTER", tip="Tay master lái vai/khuỷu/cổ tay (mô phỏng hiện ở đầu "
                                        "trang); tay cầm vẫn lái đế, J5, hút/nhả. Bấm lại (hoặc View / DỪNG) để tắt."))
        self.mode_btn.setMinimumWidth(230)
        self.mode_btn.clicked.connect(self.toggle_master)
        head = hrow(label("Điều khiển tay máy", "h1"), stretch=False)
        head.layout().setContentsMargins(16, 10, 16, 6)
        head.layout().addSpacing(16)
        head.layout().addWidget(self.mode_btn)
        self.calib_btn = button("Hiệu chỉnh góc", "primary", tip="Mở bảng đo và hiệu chỉnh vai, khuỷu, J4 (kéo trang tới đó)")
        self.calib_btn.clicked.connect(lambda: self.show_section("calib"))
        head.layout().addSpacing(8)
        head.layout().addWidget(self.calib_btn)
        self.j5c_btn = button("J5 khi hút", tip="Kéo trang tới ô chỉnh tốc độ xoay từng nhịp của J5 khi bơm bật")
        self.j5c_btn.clicked.connect(lambda: self.show_section("j5"))
        head.layout().addWidget(self.j5c_btn)
        head.layout().addStretch(1)
        head.layout().addWidget(self.pad_label)
        head.layout().addSpacing(16)
        head.layout().addWidget(self.status)
        outer.addWidget(head)

        scroll = self.scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        outer.addWidget(scroll, 1)
        page = QWidget()
        scroll.setWidget(page)
        root = QVBoxLayout(page)
        root.setContentsMargins(16, 4, 16, 24)
        root.setSpacing(14)

        base_card = Card("Đế J1", "kéo thanh (bước 0,1°), bấm − / + (±0,5°), phím mũi tên, hoặc gõ số rồi Enter")
        self.base_box = QVBoxLayout()
        self.base_box.addWidget(label("Đang chờ board…", "note"))
        holder = QWidget()
        holder.setLayout(self.base_box)
        base_card.add(holder)
        root.addWidget(base_card)

        cols = QHBoxLayout()
        cols.setSpacing(14)
        left, right = QVBoxLayout(), QVBoxLayout()
        left.setSpacing(14)
        right.setSpacing(14)
        cols.addLayout(left, 175)
        cols.addLayout(right, 100)
        root.addLayout(cols)

        left.addWidget(self._sim_card())
        left.addWidget(self._nema_card())
        left.addStretch(1)
        right.addWidget(self._joints_card())
        self.auto = AutoPick(self)
        right.addWidget(self.auto.card())
        right.addWidget(self._pump_card())
        right.addWidget(self._pad_card())
        self.calib_meas = CalibMeasure(self)
        self.calib_card = self.calib_meas.card()
        root.insertWidget(1, self.calib_card)  # full width, under the base
        right.addWidget(self._log_card())
        right.addStretch(1)
        # master arm section on the same page, at the top, shown while master mode is on: its control
        # strip, then the master sim (tools/master_sim.py) built on first use
        self.master_box = QWidget()
        self.master_lay = QVBoxLayout(self.master_box)
        self.master_lay.setContentsMargins(0, 0, 0, 0)
        self.master_lay.setSpacing(8)
        self.master_lay.addWidget(self._master_card())
        self.master_box.setVisible(False)
        root.insertWidget(0, self.master_box)
        self.sim = None
        self.sim_link = None
        self._no_wheel = NoWheel(self)
        for w in page.findChildren(QComboBox) + page.findChildren(QAbstractSpinBox):
            w.setFocusPolicy(Qt.StrongFocus)
            w.installEventFilter(self._no_wheel)

    def show_section(self, name):
        """Open a part of the page and scroll it to the top (header button, --open <name>)."""
        if name == "j5":
            QTimer.singleShot(150, lambda: (self.scroll.ensureWidgetVisible(self.pad_j5c, 50, 300),
                                            self.pad_j5c.setFocus()))
            return
        card, box = {"calib": (self.calib_card, self.calib_meas.box)}[name]
        box.btn.setChecked(True)
        # after the layout has settled: the card has just grown
        QTimer.singleShot(150, lambda: self.scroll.verticalScrollBar().setValue(max(0, card.y() - 8)))

    def _np(self, w):
        self.needs_port.append(w)
        return w

    def _sim_card(self):
        c = Card(f"Mô phỏng · H {k.H:g} · L1 {k.L1:g} · L2 {k.L2:g} mm".replace(".", ","))
        views = QHBoxLayout()
        self.side = SideView()
        self.top = TopView()
        views.addWidget(self.side, 3, Qt.AlignBottom)
        views.addWidget(self.top, 1, Qt.AlignBottom)
        vw = QWidget()
        vw.setLayout(views)
        c.add(vw)
        self.side.handle_pressed.connect(self._side_press)
        self.side.dragged.connect(self._side_drag)
        self.side.released.connect(self._side_release)
        self.side.clicked.connect(self._side_click)
        self.top.drag_angle.connect(self._top_drag)
        self.top.drag_end.connect(self._top_end)

        self.reach_l, self.height_l, self.j5_l = label("–"), label("–"), label("–")
        for w in (self.reach_l, self.height_l, self.j5_l):
            w.setStyleSheet("font-weight:600")
        c.add(hrow(label("Đầu hút: tầm với"), self.reach_l, label("mm"), 16, label("độ cao"),
                   self.height_l, label("mm"), 16, label("J5 xoay"), self.j5_l))

        self.lift_up = self._np(button("⬆ Nhấc thẳng", tip="Đầu hút đi thẳng đứng lên, giữ nguyên vị trí ngang và góc đầu hút"))
        self.lift_down = self._np(button("⬇ Hạ thẳng", tip="Đầu hút đi thẳng đứng xuống, giữ nguyên vị trí ngang và góc đầu hút"))
        self.lift_mm = QSpinBox()
        self.lift_mm.setRange(1, 200)
        self.lift_mm.setSingleStep(5)
        self.lift_mm.setValue(int(self.s["lift_mm"]))
        self.lift_mm.setSuffix(" mm")
        self.lift_mm.valueChanged.connect(lambda v: self._set("lift_mm", v))
        self.lift_up.clicked.connect(lambda: self.lift_straight(1))
        self.lift_down.clicked.connect(lambda: self.lift_straight(-1))
        self.lift_top_b = self._np(button("⇈ Lên cao nhất", tip="Đầu hút đi thẳng đứng lên tới chỗ cao nhất còn giữ "
                                                             "song song mặt đất (nút Y trên tay cầm)"))
        self.lift_top_b.clicked.connect(self.lift_top)
        c.add(hrow(self.lift_up, self.lift_down, self.lift_mm, self.lift_top_b))

        # wrist calibration
        self.trim_box = Collapsible("Hiệu chỉnh góc wrist")
        self.trim_box.inner.addWidget(label(
            "Tay cầm: D-pad ↑/↓ chỉnh đầu hút cho thẳng đứng thật, thả nút là tự lưu cho tư thế đó. "
            "Chuột: chỉnh wrist bằng các nút dưới đây rồi bấm \"Đặt\". Nên hiệu chỉnh ở 2 tư thế: hạ thấp "
            "(lúc gắp) và nhấc cao. App nhớ từng tư thế và tự nội suy ở giữa.", "note", wrap=True))
        self.trim_wrist = label("–")
        self.trim_wrist.setStyleSheet("font-weight:600")
        self.trim_wrist.setMinimumWidth(52)
        self.trim_wrist.setAlignment(Qt.AlignCenter)
        nudges = []
        for d, t in ((-1, "−1°"), (-0.2, "−0,2°"), (None, None), (0.2, "+0,2°"), (1, "+1°")):
            if d is None:
                nudges.append(self.trim_wrist)
                continue
            b = self._np(button(t))
            b.clicked.connect(lambda _=False, d=d: self._trim_nudge(d))
            nudges.append(b)
        self.trim_box.inner.addWidget(hrow(label("Wrist:"), *nudges))
        self.trim_set = self._np(button("Đặt: đầu hút đang song song mặt đất"))
        self.trim_set.clicked.connect(self._trim_set)
        clear = button("Bỏ hiệu chỉnh")
        clear.clicked.connect(self._trim_clear)
        self.trim_box.inner.addWidget(hrow(self.trim_set, clear))
        c.add(self.trim_box)

        self.tool_mode = QComboBox()
        for v, t in (("180", "Chúi xuống · mặt hút song song mặt đất"),
                     ("90", "Nằm ngang, chìa ra trước (chỉ từ ~19 cm trở lên)"),
                     ("keep", "Giữ như hiện tại"), ("free", "Tự do (với được xa nhất)")):
            self.tool_mode.addItem(t, v)
        i = self.tool_mode.findData(self.s["tool_mode"])
        self.tool_mode.setCurrentIndex(max(0, i))
        self.tool_mode.currentIndexChanged.connect(self._tool_changed)
        self.z_min = self._dspin(self.s["z_min"], -100, 500, 5, " mm")
        self.z_max = self._dspin(self.s["z_max"], -100, 600, 5, " mm")
        self.tilt = QSpinBox()
        self.tilt.setRange(0, 30)
        self.tilt.setValue(int(self.s["tilt"]))
        self.tilt.setSuffix("°")
        self.tilt.setToolTip("Cho đầu hút lệch khỏi hướng đã chọn tối đa bấy nhiêu độ khi cần, để với tới gần "
                             "đế hơn và cao hơn. 0 = luôn đúng hướng.")
        self.zone_debounce = QTimer(self, singleShot=True, interval=250, timeout=self._zone_changed)
        for w in (self.z_min, self.z_max, self.tilt):
            w.valueChanged.connect(lambda _: self.zone_debounce.start())
        self.tool_len = QDoubleSpinBox()
        self.tool_len.setRange(60.0, 200.0)
        self.tool_len.setDecimals(1)
        self.tool_len.setSingleStep(0.5)
        self.tool_len.setSuffix(" mm")
        self.tool_len.setValue(k.L4)
        self.tool_len.setKeyboardTracking(False)
        self.tool_len.setToolTip("Đo từ trục khớp cổ tay (J4) đến mặt núm hút. Đổi đầu hút dài/ngắn hơn thì sửa ở đây.")
        self.tool_len.valueChanged.connect(self._tool_len_set)
        c.add(hrow(label("Hướng đầu hút:"), self.tool_mode, 16,
                   label("Chiều dài đầu hút (L4):"), self.tool_len))
        c.add(hrow(label("Vùng làm việc: cao từ"), self.z_min, label("đến"), self.z_max, 16,
                   label("Cho nghiêng tối đa"), self.tilt))
        self.ik_msg = label("", "note")
        c.add(self.ik_msg)

        flips = [label("Hình chạy ngược tay thật? Đảo chiều:", "note")]
        for name in ("base", "shoulder", "elbow", "wrist", "gripper"):
            cb = QCheckBox(name)
            cb.setObjectName("note")
            cb.setChecked(bool(self.cal.flip.get(name)))
            cb.toggled.connect(lambda on, n=name: self._flip(n, on))
            flips.append(cb)
        c.add(hrow(*flips))
        return c

    @staticmethod
    def _dspin(v, lo, hi, step, suffix):
        w = QDoubleSpinBox()
        w.setRange(lo, hi)
        w.setDecimals(0)
        w.setSingleStep(step)
        w.setValue(v)
        w.setSuffix(suffix)
        w.setKeyboardTracking(False)
        return w

    def _nema_card(self):
        c = Card("Đế NEMA17")
        jl = self._np(button("◀ Giữ để quay trái", tip="Giữ để quay, thả để dừng"))
        jr = self._np(button("Giữ để quay phải ▶", tip="Giữ để quay, thả để dừng"))
        jl.pressed.connect(lambda: self._jog(-1))
        jr.pressed.connect(lambda: self._jog(1))
        jl.released.connect(self._jog_stop)
        jr.released.connect(self._jog_stop)
        self.base_speed = QSpinBox()
        self.base_speed.setRange(10, 360)
        self.base_speed.setSingleStep(10)
        self.base_speed.setSuffix(" °/s")
        self.base_speed.setKeyboardTracking(False)
        # arrows and typing both land here; sent after a pause because every BSPEED writes flash
        self.speed_debounce = QTimer(self, singleShot=True, interval=600, timeout=self._speed_edited)
        self.base_speed.valueChanged.connect(lambda _: self.speed_debounce.start())
        c.add(hrow(jl, jr, 12, label("Tốc độ"), self.base_speed))
        self.base_scale = label("–")
        self.base_scale.setStyleSheet("font-weight:600")
        zero = self._np(button("Đặt 0 tại đây"))
        zero.clicked.connect(lambda: self.confirm("Lấy hướng hiện tại của đế làm góc 0?") and self.send("Z"))
        c.add(hrow(label("Hệ số bước:"), self.base_scale, 12, zero))
        self.fix_cmd = QLineEdit("90")
        self.fix_real = QLineEdit()
        self.fix_real.setPlaceholderText("?")
        for w in (self.fix_cmd, self.fix_real):
            w.setFixedWidth(64)
        fix = self._np(button("Sửa"))
        fix.clicked.connect(self._bfix)
        c.add(hrow(label("Sửa hệ số: lệnh"), self.fix_cmd, label("° mà đế quay thật"), self.fix_real,
                   label("°"), fix))
        c.add(label("Đế chạy không encoder: board nhớ góc đế khi tắt nguồn. Nếu đế bị xoay bằng tay lúc tắt, "
                    "xoay về vạch 0 rồi bấm \"Đặt 0 tại đây\".", "note", wrap=True))
        return c

    def _joints_card(self):
        c = Card("Khớp")
        self.slider_box = QVBoxLayout()
        self.slider_box.setSpacing(0)
        self.slider_box.addWidget(label("Đang chờ board… (giới hạn góc lấy từ firmware)", "note"))
        holder = QWidget()
        holder.setLayout(self.slider_box)
        c.add(holder)
        for name, sub, go, save, lab in (("Home", "dựng đứng", "H", "SETHOME", "Home"),
                                         ("Mặc định", "đầu hút chúi xuống, song song mặt đất, cao nhất "
                                          "có thể ở tầm với đã chọn", None, None, None)):
            row = QFrame()
            row.setObjectName("poseRow")
            rl = QHBoxLayout(row)
            rl.setContentsMargins(8, 6, 8, 6)
            nm = QWidget()
            nl = QVBoxLayout(nm)
            nl.setContentsMargins(0, 0, 0, 0)
            nl.setSpacing(0)
            t = label(name)
            t.setStyleSheet("font-weight:600")
            nl.addWidget(t)
            nl.addWidget(label(sub, "note"))
            b1 = self._np(button("Đi tới"))
            rl.addWidget(nm, 1)
            rl.addWidget(b1)
            if go is None:  # computed pose, nothing to save; only how far out it is
                self.default_reach = QSpinBox()
                self.default_reach.setRange(40, 300)
                self.default_reach.setSingleStep(10)
                self.default_reach.setPrefix("tầm với ")
                self.default_reach.setSuffix(" mm")
                self.default_reach.setValue(int(self.s["default_reach"]))
                self.default_reach.setToolTip("Đầu hút cách trục đế bao xa ở tư thế mặc định")
                self.default_reach.valueChanged.connect(self._default_reach_changed)
                rl.insertWidget(1, self.default_reach)
                b1.clicked.connect(self.go_default)
            else:
                b2 = self._np(button("Lưu tư thế hiện tại"))
                b1.clicked.connect(lambda _=False, g=go: (self.send(g), setattr(self, "at_home", g == "H")))
                b2.clicked.connect(lambda _=False, s=save, l=lab: self.confirm(
                    f"Lưu góc hiện tại của các servo làm tư thế {l}?") and self.send(s))
                rl.addWidget(b2)
            c.add(row)
        stop = self._np(button("Dừng", "danger"))
        stop.clicked.connect(self.stop_all)
        readp = self._np(button("Đọc vị trí"))
        readp.clicked.connect(lambda: self.send("P"))
        safe = self._np(button("Gập an toàn", tip="Gập tay về tư thế Mặc định theo đường an toàn "
                                                   "(nhấc lên trước rồi mới gập), cả khi tay bị kẹt duỗi thẳng. "
                                                   "Về vị trí đã đặt bằng nút bên cạnh (chưa đặt: tư thế Mặc định)"))
        safe.clicked.connect(self.go_safe)
        set_safe = self._np(button("Đặt vị trí an toàn = hiện tại",
                                   tip="Tư thế tay máy đang có (vai, khuỷu, cổ tay) trở thành vị trí an toàn: "
                                       "LB + RB + D-pad → và nút Gập an toàn sẽ về thẳng đây"))
        set_safe.clicked.connect(self.set_safe_pose)
        c.add(hrow(stop, readp, safe, set_safe))
        self.lim_box = Collapsible("Giới hạn góc servo (lưu trong board)")
        self.lim_box.inner.addWidget(label("Servo không bao giờ được lệnh ra ngoài khoảng này. Nới rộng thì cẩn "
                                           "thận khâu va vào đế hoặc vào nhau.", "note", wrap=True))
        self.lim_rows = QVBoxLayout()
        holder = QWidget()
        holder.setLayout(self.lim_rows)
        self.lim_box.inner.addWidget(holder)
        c.add(self.lim_box)
        c.add(self._swap_box())
        return c

    def _swap_box(self):
        """Fitting a new wrist servo: mount it, line it up, and fence off the angles it must
        never be driven to (where the wrist link hits something and the servo stalls)."""
        box = Collapsible("Thay servo cổ tay · giới hạn an toàn")
        note = lambda t: box.inner.addWidget(label(t, "note", wrap=True))  # noqa: E731
        note("① THÁO khâu cổ tay khỏi bánh răng servo mới (để servo quay tự do, không vướng gì), rồi bấm "
             "nút dưới: servo quay tới góc mà đầu hút phải chúi thẳng xuống ở tư thế tay hiện tại. "
             "Lắp lại khâu sao cho đầu hút chúi xuống gần thẳng nhất có thể.")
        mount = self._np(button("① Đưa servo cổ tay về góc lắp"))
        mount.clicked.connect(self._swap_mount)
        off = self._np(button("Thả lỏng cổ tay", "danger",
                              tip="Ngừng gửi xung cho servo cổ tay: servo thôi đẩy (dùng ngay khi nó bị kẹt, kêu rè rè)"))
        off.clicked.connect(lambda: self.send("OFF 2"))
        box.inner.addWidget(hrow(mount, off))
        note("② Chỉnh từng chút cho đầu hút chúi thẳng xuống thật (vuông góc mặt đất), rồi bấm Lưu. App dời toàn "
             "bộ hiệu chỉnh cũ (Home, vị trí an toàn, giới hạn, hiệu chỉnh từng tư thế) theo độ lệch của servo "
             "mới, nên tay chạy lại y như với servo cũ.")
        self.swap_val = label("–")
        self.swap_val.setStyleSheet("font-weight:600")
        self.swap_val.setMinimumWidth(52)
        self.swap_val.setAlignment(Qt.AlignCenter)
        nudges = []
        for d, t in ((-2, "−2°"), (-0.5, "−0,5°"), (None, None), (0.5, "+0,5°"), (2, "+2°")):
            if d is None:
                nudges.append(self.swap_val)
                continue
            b = self._np(button(t))
            b.clicked.connect(lambda _=False, d=d: self._trim_nudge(d))
            nudges.append(b)
        box.inner.addWidget(hrow(label("Cổ tay:"), *nudges))
        save = self._np(button("② Đầu hút đã chúi thẳng xuống → Lưu"))
        save.clicked.connect(self._swap_save)
        box.inner.addWidget(save)
        note("③ Giới hạn an toàn: dùng nút ± ở trên đưa cổ tay TỪ TỪ về một phía tới chỗ khâu vừa chạm (hoặc gần "
             "chạm) vào phần khác, rồi bấm \"Giới hạn ở đây\" cho phía đó. Board lùi vào thêm một khoảng dự phòng "
             "và từ đó không bao giờ lệnh servo vượt qua. Làm cho cả hai phía. Nghe servo rè rè = bấm Thả lỏng ngay.")
        self.swap_margin = QDoubleSpinBox()
        self.swap_margin.setRange(0, 15)
        self.swap_margin.setDecimals(0)
        self.swap_margin.setValue(3)
        self.swap_margin.setSuffix("°")
        lo = self._np(button("Giới hạn ở đây (phía góc nhỏ)"))
        hi = self._np(button("Giới hạn ở đây (phía góc lớn)"))
        lo.clicked.connect(lambda: self._swap_limit(-1))
        hi.clicked.connect(lambda: self._swap_limit(1))
        box.inner.addWidget(hrow(lo, hi))
        self.swap_lim = label("–", "note")
        box.inner.addWidget(hrow(label("Chừa dự phòng"), self.swap_margin, 12, self.swap_lim))
        return box

    def _pump_card(self):
        c = Card("Bơm + van · GPIO5")
        self.pump_on = self._np(button("Hút (bơm + van bật)"))
        self.pump_off = self._np(button("Nhả (bơm + van tắt)"))
        self.pump_state = label("?")
        self.pump_state.setStyleSheet("font-weight:700")
        self.pump_on.clicked.connect(lambda: self.send("U1"))
        self.pump_off.clicked.connect(lambda: self.send("U0"))
        c.add(hrow(self.pump_on, self.pump_off, label("Trạng thái:"), self.pump_state))
        c.add(label("Bơm và van chung một MOSFET nên luôn bật/tắt cùng nhau.", "note"))
        return c

    def _pad_card(self):
        c = Card("Tay cầm Xbox")
        self.pad_on = QCheckBox("Dùng tay cầm")
        self.pad_on.setChecked(bool(self.s["pad"]["enabled"]))
        self.pad_on.toggled.connect(self._pad_enable)
        self.pad_state_l = label("chưa thấy tay cầm", "note")
        c.add(hrow(self.pad_on, self.pad_state_l))
        self.pad_tip = QSpinBox()
        self.pad_tip.setRange(10, 250)
        self.pad_tip.setSingleStep(10)
        self.pad_tip.setSuffix(" mm/s")
        self.pad_tip.setValue(int(self.s["pad"]["tip_speed"]))
        self.pad_tip.valueChanged.connect(lambda v: self._pad_set("tip_speed", v))
        self.pad_basev = QSpinBox()
        self.pad_basev.setRange(5, 180)
        self.pad_basev.setSingleStep(5)
        self.pad_basev.setSuffix(" °/s")
        self.pad_basev.setValue(int(self.s["pad"]["base_speed"]))
        self.pad_basev.valueChanged.connect(lambda v: self._pad_set("base_speed", v))
        self.pad_level_l = label(PAD_LEVELS[self.pad_level][0])
        self.pad_level_l.setStyleSheet("font-weight:600")
        c.add(hrow(label("Đầu hút"), self.pad_tip, 10, label("Đế"), self.pad_basev, 10,
                   label("Mức:"), self.pad_level_l))
        self.pad_hop = QSpinBox()
        self.pad_hop.setRange(0, 10)
        self.pad_hop.setSuffix(" mm")
        self.pad_hop.setValue(int(self.s["pad"].get("hop_mm", 2)))
        self.pad_hop.setToolTip("Giữ LT rồi đẩy ra/vào: đầu hút tự nhấc lên chừng này trước (một lần, không tự hạ), "
                                "để đầu hút không quệt vào vật khi cổ tay lắc. Hạ lại bằng X. 0 = tắt.")
        self.pad_hop.valueChanged.connect(lambda v: self._pad_set("hop_mm", v))
        c.add(hrow(label("Chậm (LT) + ra/vào: tự nhấc lên"), self.pad_hop))
        self.pad_wlag = QSpinBox()
        self.pad_wlag.setRange(0, 300)
        self.pad_wlag.setSingleStep(10)
        self.pad_wlag.setSuffix(" ms")
        self.pad_wlag.setValue(int(self.s["pad"].get("wrist_lag_ms", PAD_WRIST_LAG_MS)))
        self.pad_wlag.setToolTip("Cần trái: lệnh cổ tay gửi trễ chừng này so với vai/khuỷu. Servo cổ tay nhẹ phản ứng "
                                 "nhanh hơn vai/khuỷu chịu tải, nên không trễ thì đầu hút nghiêng trước rồi mới về song song. "
                                 "Đầu hút vẫn nghiêng TRƯỚC khi lên/xuống: tăng · nghiêng NGƯỢC lại (chậm hơn tay): giảm.")
        self.pad_wlag.valueChanged.connect(lambda v: self._pad_set("wrist_lag_ms", v))
        c.add(hrow(label("Cổ tay chờ vai/khuỷu"), self.pad_wlag,
                   label("(đầu hút nghiêng trước khi lên/xuống: tăng · nghiêng ngược: giảm)", "note")))
        self.pad_j5c = QSpinBox()
        self.pad_j5c.setRange(3, 14)
        self.pad_j5c.setSuffix(" °/s")
        self.pad_j5c.setValue(int(self.s["pad"].get("j5_carry_speed", J5_BEAT_SPEED)))
        self.pad_j5c.setToolTip("Khi bơm đang bật, J5 xoay từng nhịp nhỏ rồi nghỉ. Số nhỏ hơn = nghỉ lâu hơn giữa hai nhịp.")
        self.pad_j5c.valueChanged.connect(lambda v: self._pad_set("j5_carry_speed", v))
        c.add(hrow(label("J5 khi đang hút"), self.pad_j5c,
                   label(f"(xoay từng nhịp {J5_BEAT:.0f}° · còn giật: giảm · chậm quá: tăng)", "note")))
        self.hop_ref = None  # z the slow in/out lift started from (None: not lifted since the last up/down)
        self.z_lock = None   # height preset the tip is held at (None: free)
        hs = []
        self.height_spins = []
        for i, txt in enumerate(("Độ cao 1 (bấm cần trái)", "Độ cao 2 (bấm cần phải)")):
            sb = QSpinBox()
            sb.setRange(30, 250)
            sb.setSuffix(" mm")
            sb.setValue(int(self.s["heights"][i]))
            sb.setToolTip("Độ cao đầu hút so với mặt bàn đặt đế (số \"Cao\" trên hình)")
            sb.valueChanged.connect(lambda v, i=i: self._height_set(i, v))
            self.height_spins.append(sb)
            hs += [label(txt), sb, 10]
        c.add(hrow(*hs))
        self.pad_mode_l = label("song song mặt đất", "good")
        c.add(hrow(label("Chế độ:"), self.pad_mode_l, label("(bấm RT để đổi)", "note")))
        tip = ("Khi đi chậm, servo chỉ nhúc nhích khi lệch quá vùng chết của nó, nên các khớp "
                                 "chạy giật từng nấc, khớp này rồi mới tới khớp kia. Bù này cho xung servo đi trước "
                                 "một chút theo hướng đang chạy để servo bám theo ngay. Bỏ khi dừng: tay máy không "
                                 "lệch khỏi chỗ dừng. Vẫn giật từng nấc / khớp không nhúc nhích: tăng lên. Rung hoặc lắc khi "
               "đi: giảm xuống. Vai và khuỷu chịu tải nặng nên thường cần nhiều hơn cổ tay.")
        self.deadband = []  # S0 vai, S1 khuỷu, S2 cổ tay
        self.last_db_sent = [None] * 3
        self.db_debounce = QTimer(self, singleShot=True, interval=600, timeout=self._db_edited)
        boxes = []
        for i, name in enumerate(("S0 vai", "S1 khuỷu", "S2 cổ tay")):
            b = QDoubleSpinBox()
            b.setRange(0.0, 2.0)
            b.setDecimals(2)
            b.setSingleStep(0.05)
            b.setSuffix("°")
            b.setKeyboardTracking(False)
            b.setToolTip(tip)
            b.valueChanged.connect(lambda _: self.db_debounce.start())
            self.deadband.append(b)
            boxes += [label(name), b, 6]
        c.add(hrow(label("Bù vùng chết servo khi đi chậm:")))
        c.add(hrow(*boxes, label("(không nhúc nhích / giật: tăng · rung: giảm)", "note")))
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(2)
        rows = [
            ("Cần trái ↔ / ↕", "đầu hút ra–vào / lên–xuống"),
            ("Cần phải ↔", "xoay đế J1"),
            ("RT (bấm)", "hạ xuống 18 mm thật nhanh (đầu hút vẫn song song)"),
            ("D-pad ← / →", "giữ: xoay J5 trái / phải · thả: dừng (LB / RB cũng được)"),
            ("LT (giữ)", "chế độ chậm: mọi phần đi ở tốc độ chậm cố định để chỉnh tinh"),
            ("A / B", "hút / nhả"),
            ("Y (giữ)", "đi thẳng lên (đầu hút song song), thả là dừng"),
            ("X (giữ)", "từ từ đi thẳng xuống, thả là dừng"),
            ("D-pad ↑ / ↓", "chỉnh đầu hút thẳng đứng thật: ↑ chĩa ra, ↓ chĩa vào (bấm 0,1° · giữ 2°/s, tự lưu)"),
            ("Menu (≡)", "về vị trí ổn định (Mặc định)"),
            ("LB + RB + D-pad →", "VỀ VỊ TRÍ AN TOÀN (cả khi tay bị kẹt duỗi thẳng)"),
            ("LB + RB + D-pad ←", "về Home (dựng đứng) · sau đó vẩy cần trái xuống = về vị trí an toàn"),
            ("Bấm cần trái / phải", "độ cao 1 / độ cao 2: đi thẳng lên/xuống tới đó rồi giữ độ cao khi ra/vào"),
            ("View (⧉)", "DỪNG tất cả"),
        ]
        for r, (a, b) in enumerate(rows):
            ka = label(a)
            ka.setStyleSheet("font-weight:600")
            grid.addWidget(ka, r, 0)
            grid.addWidget(label(b, "note"), r, 1)
        gw = QWidget()
        gw.setLayout(grid)
        c.add(gw)
        c.add(label("Khi bật TAY MASTER: tay master lái vai / khuỷu / cổ tay; tay cầm chỉ còn cần phải (đế), "
                    "D-pad ← / → hoặc LB / RB (J5), A / B (hút / nhả), LT (chậm), View (DỪNG, tắt tay master).", "note", wrap=True))
        c.add(label("Tay cầm PS4 cũng dùng được khi không cắm Xbox (cắm cả hai thì Xbox được ưu tiên): "
                    "✕ = A, ○ = B, □ = X, △ = Y, L1 / R1 = LB / RB, L2 / R2 = LT / RT, "
                    "SHARE = View, OPTIONS = Menu.", "note", wrap=True))
        return c

    def _master_card(self):
        c = Card("Tay lớn bám tay master",
                 "home: đặt tay master ở tư thế home rồi bấm \"Ghi chiết áp\" bên dưới · View / DỪNG = dừng")
        self.master_light = label("● chưa bám", "status")
        self.master_light.setStyleSheet("font-weight:700")
        self.master_start = self._np(button("Bắt đầu bắt chước"))
        self.master_start.clicked.connect(self.master.start)
        self.master_stop = self._np(button("Dừng bắt chước"))
        self.master_stop.clicked.connect(lambda: self.master.stop())
        self.master_sw = label("Công tắc: –")
        self.master_msg = label("", "note", wrap=True)
        self.master_j1 = QCheckBox("Master lái đế (J1)")
        self.master_j1.setToolTip("Tắt: đế xoay bằng cần phải tay cầm. Chiết áp J1 nhiễu thì chỉ đế đứng chờ. "
                                  "Chỉ đổi được khi đã dừng bắt chước.")
        self.master_j1.setChecked("base" in self.master.use)
        self.master_j1.toggled.connect(self._master_use_base)
        to_pad = self._np(button("Về điều khiển Xbox", tip="Tắt tay master, tay cầm Xbox điều khiển lại toàn bộ tay máy"))
        to_pad.clicked.connect(self.toggle_master)
        c.add(hrow(self.master_light, self.master_start, self.master_stop, 16, self.master_j1, 16, self.master_sw, 24, to_pad))
        c.add(self.master_msg)
        self.master_card = c
        return c

    def _master_use_base(self, on):
        self.master.use_joint("base", on)
        self._sim_unused()

    def _sim_unused(self):
        if self.sim is not None:
            self.sim.unused = {i for i, n in enumerate(MASTER_JOINTS) if n not in self.master.use}

    def toggle_master(self):
        if self.master.on:
            self.master.exit()
            self.ik("Đã về tay cầm Xbox")
        else:
            if hasattr(self, "auto"):
                self.auto.abort()
            self.stop_lift()
            self._pad_finish()
            self._open_sim()
            self.master.enter()
        self._master_ui()

    def _open_sim(self):
        """Build the master sim on first use: same widget as tools/master_sim.py, on this app's port."""
        if self.sim is not None:
            return
        import os
        tools = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if tools not in sys.path:
            sys.path.insert(0, tools)
        from master_sim import Sim
        from .master_link import SharedLink
        self.sim_link = SharedLink(self.send, self.port_now)
        self.sim_link.set_port(self.port_now, self.status.text())
        self.sim = Sim(self.port_now or "COM", link=self.sim_link)
        self.sim.timer.stop()  # runs only while master mode is on
        self.sim.setMinimumHeight(700)
        self.sim.setStyleSheet(self.sim.styleSheet() + " Sim{border-radius:10px}")
        self.master_lay.addWidget(self.sim, 1)
        self._sim_unused()

    def _master_tick(self):
        now = time.monotonic()
        dt = min(0.05, now - self.master_t)
        self.master_t = now
        self.master.tick(now, dt)
        if now - self.master_ui_t >= 0.1:
            self.master_ui_t = now
            self._master_ui()

    def _master_ui(self):
        m = self.master
        on = m.on
        show = on and self.sim is not None
        if self.master_box.isVisible() != show:
            self.master_box.setVisible(show)
            if self.sim is not None:
                if show:
                    self.sim_link.inbox.clear()
                    self.sim.timer.start()
                else:
                    self.sim.timer.stop()
        self.mode_btn.setText("Tắt TAY MASTER" if on else "Bật TAY MASTER")
        if not on:
            return
        light = {"idle": ("● chưa bám", "status"), "waiting": ("● đang chờ số đo", "status"),
                 "approach": ("● đang đi tới", "good"), "follow": ("● ĐANG BÁM", "good"),
                 "lost": ("● MẤT TÍN HIỆU", "bad")}[m.state]
        if m.moving and m.hold is not None:
            light = ("● NHIỄU: đứng chờ", "bad")
        elif m.moving and m.base_hold is not None:
            light = ("● ĐANG BÁM, đế chờ hết nhiễu", "bad")
        self.master_light.setText(light[0])
        set_obj(self.master_light, light[1])
        self.master_light.setStyleSheet("font-weight:700" + (";color:#d29922" if m.state == "approach" else ""))
        self.master_start.setEnabled(self.connected and not m.moving and m.state != "waiting")
        self.master_stop.setEnabled(m.moving)
        self.master_j1.setEnabled(not m.moving and m.state != "waiting")
        self.master_msg.setText(m.msg)
        set_obj(self.master_msg, "bad" if m.bad else "note")
        v = m.switch_volts()
        self.master_sw.setText("Công tắc: NHẢ (không có tín hiệu)" if v is None or m.cut else
                               f"Công tắc: {'HÚT' if v > 2.0 else 'NHẢ' if v < 1.0 else 'lưng chừng'}")
        if self.sim is not None:
            self.sim.lock(m.moving or m.state == "waiting")
            for n, j in self.joints.items():  # its grey arm = where the big arm is now, not the last P reply
                if j.deg is not None or j.preview is not None:
                    self.sim.board[n] = (self.angle_of(n), j.lo, j.hi)
        if m.moving:  # sliders and drawing follow the planned pose
            for n in MASTER_JOINTS:
                if n in m.c and n in self.joints:
                    self.show_preview(self.joints[n], round(m.c[n], 1), redraw=False)
            self.draw()

    def _log_card(self):
        c = Card("Nhật ký")
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(600)
        self.log_box.setFixedHeight(170)
        c.add(self.log_box)
        self.cmd_in = QLineEdit()
        self.cmd_in.setPlaceholderText("Gõ lệnh, ví dụ S0 90 · ? để xem mọi lệnh")
        go = self._np(button("Gửi"))
        self.cmd_in.returnPressed.connect(self._cmd)
        go.clicked.connect(self._cmd)
        row = hrow(self.cmd_in, go, stretch=False)
        row.layout().setStretch(0, 1)
        c.add(row)
        return c

    def _retheme(self):
        QApplication.setPalette(theme.palette())
        self.setStyleSheet(theme.stylesheet())
        self.draw_workspace()
        self.update()

    # ---------- helpers ----------

    def confirm(self, text) -> bool:
        return QMessageBox.question(self, "Xác nhận", text) == QMessageBox.Yes

    def _set(self, key, value):
        self.s[key] = value
        cfg.save_app(self.s)

    def send(self, cmd: str):
        if self.link is not None:
            self.link.send(cmd)

    def log(self, text):
        self.log_box.appendPlainText(text)

    def ik(self, text, bad=False):
        self.ik_msg.setText(text)
        self.ik_msg.setStyleSheet(f"color: {theme.tokens()['warn']}" if bad else "")

    def _cmd(self):
        cmd = self.cmd_in.text().strip()
        if cmd:
            self.log(f"> {cmd}")
            self.send(cmd)
        self.cmd_in.clear()

    # ---------- connection ----------

    def set_connected(self, port_name: str, why: str = ""):
        on = bool(port_name)
        self.port_now = port_name
        if getattr(self, "sim_link", None) is not None:
            self.sim_link.set_port(port_name, why)
        self.status.setText(f"Đã kết nối {port_name}" if on else (why or "Chưa kết nối"))
        set_obj(self.status, "statusOn" if on else "status")
        # the limit rows are rebuilt when the board reports its joints: forget their deleted buttons
        # (touching one raises, and the arm would not hear that the port is gone)
        self.needs_port = [w for w in self.needs_port if isValid(w)]
        for w in self.needs_port:
            w.setEnabled(on)
        for j in self.joints.values():
            if j.row:
                j.row.enable(on)
        if on and not self.connected:
            QTimer.singleShot(300, self._hello)
        if not on:
            self.stop_lift()
            if self.master.on:  # the board restarts when the port comes back: start again by hand
                self.master.lose_port()
                self._master_ui()
        self.connected = on

    def _hello(self):
        for c in ("?", "P", "BSCALE", "BSPEED", "DB"):
            self.send(c)

    # ---------- board replies ----------

    def on_line(self, line: str):
        line = line.strip()
        if self.sim_link is not None and self.master.on:
            self.sim_link.feed(line)  # the master sim page sees every board line too
        if line.startswith("A "):  # master arm readings, 50 per second: not into the log
            if line.startswith("A ERR") or line.startswith("A ADDR"):
                self.log(line)
            self.master.feed(line)
            return
        base = self.joints.get("base")
        quiet = (((self.drag_mode or self.pad_arm) and RE["group"].match(line))
                 or (base is not None and base.dragging and line.startswith("base -> ")))
        if not quiet:
            self.log(line)
        self.handle_line(line)

    def handle_line(self, line: str):
        m = RE["help"].match(line)
        if m:
            n = m.group(1)
            return self.define_joint(f"S{n}", m.group(2), float(m.group(3)), float(m.group(4)))
        if (m := RE["base"].match(line)):
            return self.define_joint("B", "base", float(m.group(1)), float(m.group(2)))
        if (m := RE["status"].match(line)):
            return self.show_angle(self.joints.get(m.group(2)), float(m.group(3)), bool(m.group(4)))
        if (m := RE["move"].match(line)):
            return self.show_angle(self.joints.get(m.group(1)), float(m.group(2)), False)
        if (m := RE["group"].match(line)):
            for i, v in enumerate(m.group(1).split()):
                self.show_angle(self.by_key(f"S{i}"), float(v), False)
            return
        if (m := RE["speed"].match(line)):
            self.base_speed.blockSignals(True)
            self.base_speed.setValue(int(float(m.group(1))))
            self.base_speed.blockSignals(False)
            self.last_speed_sent = int(float(m.group(1)))
            return
        if (m := RE["db"].match(line)):
            vals = [float(v) for v in m.group(1).split()]
            if len(vals) == 1:  # old firmware: one value for all
                vals *= 3
            for i, b in enumerate(self.deadband):
                if i < len(vals):
                    b.blockSignals(True)
                    b.setValue(vals[i])
                    b.blockSignals(False)
                    self.last_db_sent[i] = round(vals[i], 2)
            return
        if (m := RE["scale"].match(line)):
            self.base_scale.setText(f"×{float(m.group(1)):.3f} ({m.group(2)} bước/°)")
            return
        if (m := RE["baseAt"].match(line)):
            return self.show_angle(self.joints.get("base"), float(m.group(1)), False)
        if (m := RE["pump"].match(line)):
            return self.show_pump(m.group(1) == "on")
        if (m := RE["home"].match(line)):
            return self.new_home(m.group(1), float(m.group(2)))
        if (m := RE["reach"].match(line)):
            return self.new_reach(m.group(1), float(m.group(2)))
        if RE["zero"].match(line):
            return self.send("P")  # show the new base angle
        if RE["ready"].match(line):
            self._hello()

    def by_key(self, key):
        return next((j for j in self.joints.values() if j.key == key), None)

    # ---------- joints and sliders ----------

    def define_joint(self, key, name, lo, hi):
        old = self.joints.get(name)
        if old and old.lo == lo and old.hi == hi:
            return
        j = Joint(key, name, lo, hi)
        if old:
            j.deg, j.off = old.deg, old.off
        self.joints[name] = j
        self.render_sliders()
        self.render_limits()
        self.draw_workspace()
        self.calib_meas.joints_changed()

    def render_sliders(self):
        for box in (self.slider_box, self.base_box):
            while box.count():
                w = box.takeAt(0).widget()
                if w:
                    w.deleteLater()
        servos = sorted((j for j in self.joints.values() if j.key != "B"), key=lambda j: j.key)
        if "base" in self.joints:
            j = self.joints["base"]
            j.row = JointRow(self, j)
            j.row.enable(self.connected)
            self.base_box.addWidget(j.row)
        else:
            self.base_box.addWidget(label("Đang chờ board…", "note"))
        for i, j in enumerate(servos):
            if i:
                sep = QFrame()
                sep.setObjectName("sep")
                self.slider_box.addWidget(sep)
            j.row = JointRow(self, j)
            j.row.enable(self.connected)
            self.slider_box.addWidget(j.row)
        self.draw()

    def render_limits(self):
        while self.lim_rows.count():
            w = self.lim_rows.takeAt(0).widget()
            if w:
                w.deleteLater()
        for j in sorted((j for j in self.joints.values() if j.key != "B"), key=lambda j: j.key):
            lo, hi = QLineEdit(f"{j.lo:g}"), QLineEdit(f"{j.hi:g}")
            for w in (lo, hi):
                w.setFixedWidth(64)
                w.setAlignment(Qt.AlignRight)
            b = self._np(button("Lưu"))
            b.setEnabled(self.connected)
            nm = label(f"{j.key} {j.name}")
            nm.setFixedWidth(110)

            def save(_=False, j=j, lo=lo, hi=hi):
                try:
                    a, c = float(lo.text().replace(",", ".")), float(hi.text().replace(",", "."))
                except ValueError:
                    return self.ik("Giới hạn phải là số", True)
                if not (0 <= a < c <= 180):
                    return self.ik("Giới hạn phải là 0 ≤ min < max ≤ 180", True)
                if self.confirm(f"Đặt giới hạn {j.name}: {a:g} → {c:g}°?"):
                    self.send(f"LIM {j.key[1:]} {a:g} {c:g}")
            b.clicked.connect(save)
            self.lim_rows.addWidget(hrow(nm, lo, hi, b))

    def typed(self, j: Joint, num: float):
        d = j.clamp(num)
        self.show_preview(j, d)
        j.pending = d
        self.flush(j)

    def on_slide(self, j: Joint, v: float):
        d = j.clamp(v)
        self.show_preview(j, d)
        j.pending = d
        if time.monotonic() - j.last_sent >= SEND_INTERVAL:
            self.flush(j)

    def nudge(self, j: Joint, step: float):
        if not self.connected:
            return
        base = j.pending if j.pending is not None else j.preview if j.preview is not None else \
            j.deg if j.deg is not None else (j.row.slider.value() / 10 if j.row else 0)
        d = round(j.clamp(base + step), 1)
        self.show_preview(j, d)
        j.pending = d
        self.flush(j)

    def show_preview(self, j: Joint, d: float, redraw=True):
        j.preview = d
        if j.row:
            j.row.set_slider(d)
            j.row.val.setText(f"{d:.1f}")
            set_obj(j.row.val, "val")
        if redraw:
            self.draw()

    def flush(self, j: Joint):
        if j.pending is None:
            return
        self.send(j.cmd(j.pending))
        j.pending = None
        j.last_sent = time.monotonic()

    def show_angle(self, j: Joint | None, d: float, off: bool):
        """Board-reported angle; ignored while that joint is being held (mouse or pad)."""
        if j is None:
            return
        j.deg, j.off = d, off
        if j.row is None or j.dragging or j.pending is not None:
            return
        j.preview = None
        j.row.set_slider(d)
        if not j.row.val.hasFocus():
            j.row.val.setText(f"{d:.1f}")
            set_obj(j.row.val, "valOff" if off else "val")
        self.draw()

    def _flush_tick(self):
        now = time.monotonic()
        for j in self.joints.values():
            if j.pending is not None and now - j.last_sent >= SEND_INTERVAL:
                self.flush(j)
        if self.arm_pending and now - self.arm_last >= SEND_INTERVAL:
            self.flush_arm()

    # ---------- kinematics glue ----------

    def angle_of(self, name) -> float:
        j = self.joints.get(name)
        if j is not None:
            if j.preview is not None:
                return j.preview
            if j.deg is not None:
                return j.deg
        return self.cal.upright.get(name, 0.0)

    def pose(self):
        return self.cal.tilts([self.angle_of(n) for n in k.ARM])

    def ranges(self):
        return [self.cal.tilt_range(n, self.joints[n].lo, self.joints[n].hi) for n in k.ARM]

    def arm_ready(self) -> bool:
        return all(n in self.joints for n in k.ARM)

    def z_band(self):
        lo = self.z_min.value()
        return lo, max(lo, self.z_max.value())

    def wanted_phi(self):
        mode = self.tool_mode.currentData()
        return None if mode == "free" else k.tool_dir(self.pose()) if mode == "keep" else float(mode)

    def ready(self) -> bool:
        if self.connected and self.arm_ready():
            return True
        self.ik("Kết nối board trước", True)
        return False

    def go_to(self, x, z, idx, phi, live):
        if idx == 3 and phi is not None:
            lo = self.z_band()[0]
            q, miss = k.solve_ik_phi((x, z), phi, self.pose(), self.ranges(), lo, self.tilt.value())
        else:
            q, miss = k.solve_ik((x, z), idx, phi, self.pose(), self.ranges())
        what = ["", "J3", "J4", "Đầu hút"][idx]
        if miss > 3:
            self.ik(f"{what}: ngoài tầm với, tới điểm gần nhất (lệch {miss:.0f} mm)", True)
        else:
            self.ik(f"{what} → ({x:.0f}, {z:.0f}) mm")
        self.set_arm(q, live)

    def set_arm(self, q, live, interval=SEND_INTERVAL, vel=None):
        """Tilts -> servo targets. live = still moving: streamed (JS, no reply), throttled.
        vel: servo speeds (deg/s) by joint name, sent with a stream so the board moves at the
        target's own speed instead of chasing it."""
        self.arm_vel = vel
        pending = {}
        sv = self.cal.servos(q)
        for i, n in enumerate(k.ARM):
            j = self.joints[n]
            # streamed: 0.01 deg, so slow moves change smoothly instead of in 0.1 deg steps
            d = round(sv[i], 2 if live else 1)
            j.dragging = live
            self.show_preview(j, d, redraw=False)
            pending[n] = d
        self.arm_pending = pending
        self.arm_stream = live
        if not live or time.monotonic() - self.arm_last >= interval:
            self.flush_arm()
        self.draw()  # once, not once per joint: keeps the control loop on time

    def flush_arm(self, extra: dict | None = None):
        pending = dict(self.arm_pending or {})
        if extra:
            pending.update(extra)
        if not pending:
            return
        parts = []
        fmt = "{:.2f}" if self.arm_stream else "{:.1f}"
        vel = self.arm_vel if self.arm_stream else None
        for i in range(4):
            j = self.by_key(f"S{i}")
            if j and j.name in pending:
                p = fmt.format(pending[j.name])
                if vel is not None and j.name in vel:
                    p += f":{vel[j.name]:.1f}"
                parts.append(p)
            else:
                parts.append("*")
        while parts and parts[-1] == "*":
            parts.pop()
        self.send(("JS " if self.arm_stream else "J ") + " ".join(parts))
        if self.arm_stream:  # no reply comes back: what was sent is what the board aims at
            for n, d in pending.items():
                self.joints[n].deg = d
        self.arm_pending = None
        self.arm_last = time.monotonic()

    # ---------- drawing ----------

    def draw(self):
        if not hasattr(self, "side"):
            return
        q = self.pose()
        pts = k.chain(*q)
        self.side.pts = pts
        self.side.z_lo, self.side.z_hi = self.z_band()
        self.side.update()
        self.reach_l.setText(f"{pts[3][0]:.0f}")
        self.height_l.setText(f"{pts[3][1]:.0f}")
        self.j5_l.setText(f"{self.angle_of('gripper'):.0f}°" if "gripper" in self.joints else "–")
        self.trim_wrist.setText(f"{self.angle_of('wrist'):.1f}°" if "wrist" in self.joints else "–")
        self.swap_val.setText(self.trim_wrist.text())
        w = self.joints.get("wrist")
        self.swap_lim.setText(f"giới hạn cổ tay hiện tại: {w.lo:g}° → {w.hi:g}°" if w else "–")
        j1 = self.angle_of("base") if "base" in self.joints else 0.0
        self.top.angle = j1 * self.cal.sign("base")
        self.top.label = f"{j1:.1f}°"
        self.top.live = False
        self.top.update()
        q = self.pose()
        t = self.cal.trim_at(q[0] + q[1])
        n = len(self.cal.wrist_pts)
        self.trim_box.set_title("Hiệu chỉnh góc wrist" + (f"  (đang bù {t:+.1f}°" if t else "")
                                + (f", {n} tư thế)" if n else ")" if t else ""))

    def draw_workspace(self):
        if not self.arm_ready():
            return
        lo, hi = self.z_band()
        phi = self.wanted_phi()
        grid = k.workspace(self.ranges(), phi, 0 if phi is None else self.tilt.value(), lo, hi)
        self.side.set_workspace(grid)
        self.draw()

    def _tool_changed(self):
        self._set("tool_mode", self.tool_mode.currentData())
        self.draw_workspace()

    def _zone_changed(self):
        self.s["z_min"], self.s["z_max"] = self.z_min.value(), self.z_max.value()
        self.s["tilt"] = self.tilt.value()
        cfg.save_app(self.s)
        self.draw_workspace()

    def _flip(self, name, on):
        self.cal.flip[name] = on
        cfg.save_app(self.s)
        self.draw()
        self.draw_workspace()

    # ---------- side view mouse ----------

    def _clamp_z(self, idx, z):
        if idx == 3:
            lo, hi = self.z_band()
            return min(hi, max(lo, z))
        return max(0.0, z)

    def _side_press(self, idx):
        if not self.ready():
            self.side.drag_idx = None
            return
        self.stop_lift()
        self.drag_mode = (idx, self.wanted_phi() if idx == 3 else None)

    def _side_drag(self, idx, x, z):
        if not self.drag_mode:
            return
        z = self._clamp_z(idx, z)
        self.side.target = (x, z)
        self.go_to(x, z, idx, self.drag_mode[1], True)

    def _side_release(self):
        if not self.drag_mode:
            return
        self.drag_mode = None
        self.side.target = None
        for n in k.ARM:
            self.joints[n].dragging = False
        if self.arm_pending:
            self.arm_stream = False
            self.flush_arm()
        else:  # end the stream with a normal command so the board reports where it is
            self.send("J " + " ".join(f"{self.angle_of(n):.1f}" for n in k.ARM))
        if self.tool_mode.currentData() == "keep":
            self.draw_workspace()
        self.draw()

    def _side_click(self, x, z):
        if not self.ready():
            return
        self.stop_lift()
        z = self._clamp_z(3, z)
        self.side.target = (x, z)
        self.go_to(x, z, 3, self.wanted_phi(), False)
        if self.tool_mode.currentData() == "keep":
            self.draw_workspace()

    # ---------- top view ----------

    def _top_drag(self, a):
        j = self.joints.get("base")
        if not self.connected or j is None:
            return
        b = a * self.cal.sign("base")
        prev = j.preview if j.preview is not None else j.deg if j.deg is not None else 0.0
        if abs(b - prev) > 180:  # crossing the back: stay at the end it was near
            b = j.hi if prev > 0 else j.lo
        j.dragging = True
        self.show_preview(j, round(j.clamp(b), 1))
        j.pending = j.preview

    def _top_end(self):
        j = self.joints.get("base")
        if j is not None and j.dragging:
            j.dragging = False
            self.flush(j)

    # ---------- lift / lower straight ----------

    def stop_lift(self):
        if self.lift_timer is None:
            return
        self.lift_timer.stop()
        self.lift_timer = None
        for n in k.ARM:
            if n in self.joints:
                self.joints[n].dragging = False

    def lift_straight(self, direction: int):
        if not self.ready():
            return
        self.stop_lift()
        q0 = self.pose()
        p0 = k.chain(*q0)[3]
        phi = k.tool_dir(q0)
        lo, hi = self.z_band()
        z_end = min(hi, max(lo, p0[1] + direction * self.lift_mm.value()))
        what = "Nhấc" if direction > 0 else "Hạ"
        if (z_end - p0[1]) * direction < 0.5:
            self.ik(f"{what} thẳng: đã ở {'cao nhất' if direction > 0 else 'thấp nhất'} của vùng làm việc "
                    f"({z_end:.0f} mm)", True)
            return
        n = max(1, math.ceil(abs(z_end - p0[1]) / LIFT_STEP_MM))
        state = {"i": 0}

        def step():
            state["i"] += 1
            i = state["i"]
            z = p0[1] + (z_end - p0[1]) * i / n
            q, miss = k.solve_ik_phi((p0[0], z), phi, self.pose(), self.ranges(), lo, 0)
            if miss > 1.5:
                self.stop_lift()
                self.arm_stream = False
                self.flush_arm()
                self.ik(f"{what} thẳng dừng ở {z - (z_end - p0[1]) / n:.0f} mm: đi tiếp thì không giữ được "
                        f"đường thẳng đứng", True)
                return
            self.set_arm(q, i < n)
            if i >= n:
                self.stop_lift()
                self.ik(f"{what} thẳng xong: độ cao {z_end:.0f} mm, tầm với {p0[0]:.0f} mm")

        self.ik(f"{what} thẳng {abs(z_end - p0[1]):.0f} mm…")
        self.lift_timer = QTimer(self, interval=LIFT_STEP_MS, timeout=step)
        self.lift_timer.start()
        step()

    def lift_top(self):
        """Lift the held object straight up (same reach, same tool direction: parallel to the
        floor) to the highest point the joints allow, gently speeding up and slowing down."""
        if not self.ready():
            return
        self.stop_lift()
        self._pad_finish(send_final=False)
        q0 = self.pose()
        x, z0 = k.chain(*q0)[3]
        phi = self.wanted_phi() if self.wanted_phi() is not None else k.tool_dir(q0)
        lo, hi = self.z_band()
        rng = self.ranges()
        bend = 1 if q0[1] >= 0 else -1
        r2 = list(rng)  # same bend side, never straighter than MIN_BEND (no dead point)
        r2[1] = (max(rng[1][0], MIN_BEND), rng[1][1]) if bend > 0 else (rng[1][0], min(rng[1][1], -MIN_BEND))
        # the start: the tool may be a little off parallel; that is fixed on the way up
        start = k.ik_exact((x, z0), phi, bend, r2)
        z_top, prev = z0, start
        z = z0
        while start is not None and z < hi:
            z = min(hi, z + 0.5)
            q = k.ik_exact((x, z), phi, bend, r2)
            if q is None or max(abs(a - b) for a, b in zip(q, prev)) > 5:
                break
            z_top, prev = z, q
        if start is None or z_top - z0 < 1:
            self.ik(f"Nhấc lên cao nhất: đã ở cao nhất có thể giữ đầu hút song song ({z0:.0f} mm, "
                    f"tầm với {x:.0f} mm)", True)
            return
        dist = z_top - z0
        T = max(0.6, 1.5 * dist / LIFT_TOP_SPEED)  # smooth profile, peak = 1.5 x the mean speed
        n = max(2, math.ceil(T / 0.02))
        path = []
        for i in range(1, n + 1):
            f = (1 - math.cos(math.pi * i / n)) / 2
            q = k.ik_exact((x, z0 + dist * f), phi, bend, r2)
            path.append(q if q is not None else path[-1] if path else start)
        # blend from where the arm really is into the exact path over the first few steps
        blend = min(10, n)
        for i in range(blend):
            w = (i + 1) / blend
            path[i] = [q0[j] + (path[i][j] - q0[j]) * w for j in range(3)]
        state = {"i": 0, "prev": q0}

        def step():
            i = state["i"]
            q = path[i]
            last = i == len(path) - 1
            self.set_arm(q, not last, 0.0, None if last else self._servo_vel(state["prev"], q, 0.02))
            state["prev"] = q
            state["i"] += 1
            if last:
                self.stop_lift()
                self.ik(f"Nhấc lên cao nhất xong: cao {z_top:.0f} mm, tầm với {x:.0f} mm, đầu hút song song")

        self.ik(f"Nhấc thẳng lên cao nhất: {z0:.0f} → {z_top:.0f} mm…")
        self.side.target = (x, z_top)
        self.lift_timer = QTimer(self, interval=20, timeout=step)
        self.lift_timer.setTimerType(Qt.PreciseTimer)
        self.lift_timer.start()
        step()

    def drop(self, dz):
        """Straight down dz mm, same reach, tool parallel the whole way, quick but smooth."""
        if not self.ready():
            return
        self.stop_lift()
        self._pad_finish(send_final=False)
        self.z_lock = None
        q0 = self.pose()
        x, z0 = k.chain(*q0)[3]
        z1 = max(self.z_band()[0], z0 - dz)
        if z0 - z1 < 0.5:
            self.ik(f"RT: đã ở thấp nhất của vùng làm việc ({z0:.0f} mm)", True)
            return
        phi = self.wanted_phi() if self.wanted_phi() is not None else k.tool_dir(q0)
        bend = 1 if q0[1] >= 0 else -1
        rng = self.ranges()
        r2 = list(rng)
        r2[1] = (max(rng[1][0], MIN_BEND), rng[1][1]) if bend > 0 else (rng[1][0], min(rng[1][1], -MIN_BEND))
        q1 = k.ik_exact((x, z1), phi, bend, r2)
        if q1 is None:
            self.ik("RT: không hạ thẳng xuống được ở đây mà giữ đầu hút song song", True)
            return
        # One straight vertical line, tool parallel all the way. Its duration keeps every servo
        # well inside its speed and acceleration (DROP_MARGIN of SERVO_LIMITS), so the loaded
        # shoulder and elbow can really follow. They still respond a little later than the light
        # wrist servo, which made the tool scoop: so the wrist's part is sent DROP_WRIST_LAG
        # ticks later, in step with where shoulder and elbow really are.
        s0, s1 = self.cal.servos(q0), self.cal.servos(q1)
        T = 0.15
        for i, nm in enumerate(k.ARM):
            d = abs(s1[i] - s0[i])
            vmax, amax = SERVO_LIMITS[nm]
            T = max(T, math.pi / 2 * d / (DROP_MARGIN * vmax), math.pi * math.sqrt(d / (2 * DROP_MARGIN * amax)))
        n = max(3, math.ceil(T / 0.02))
        line = []
        for i in range(1, n + 1):
            f = (1 - math.cos(math.pi * i / n)) / 2
            q = k.ik_exact((x, z0 + (z1 - z0) * f), phi, bend, r2)
            line.append(q if q is not None else (line[-1] if line else q0))
        line[-1] = q1
        lag = DROP_WRIST_LAG
        path = []
        for i in range(n + lag):
            big = line[min(i, n - 1)]
            wr = line[i - lag][2] if i >= lag else q0[2]
            path.append([big[0], big[1], wr])
        state = {"i": 0, "prev": q0}

        def step():
            q = path[state["i"]]
            last = state["i"] == len(path) - 1
            self.set_arm(q, not last, 0.0, None if last else self._servo_vel(state["prev"], q, 0.02))
            state["prev"] = q
            state["i"] += 1
            if last:
                self.stop_lift()
                self.ik(f"RT: đã hạ {z0 - z1:.0f} mm → cao {z1:.0f} mm")

        self.lift_timer = QTimer(self, interval=20, timeout=step)
        self.lift_timer.setTimerType(Qt.PreciseTimer)
        self.lift_timer.start()
        step()

    def _tool_len_set(self, v):
        k.L4 = float(v)
        self.s["tool_len"] = k.L4
        cfg.save_app(self.s)
        self.draw_workspace()
        self.draw()

    def _height_set(self, i, v):
        self.s["heights"][i] = v
        cfg.save_app(self.s)

    def go_height(self, slot):
        """Height preset (LS = 1, RS = 2): the tip goes straight up or down, same reach, tool
        parallel, to that height and stays there for in/out moves. It always arrives from above
        (a little higher first when coming from below): the joints' play then sits the same way
        every time, so the tool lands at the same height every time."""
        if not self.ready():
            return
        z_goal = float(self.s["heights"][slot - 1])
        self.stop_lift()
        self._pad_finish(send_final=False)
        q0 = self.pose()
        x, z0 = k.chain(*q0)[3]
        phi = self.wanted_phi() if self.wanted_phi() is not None else k.tool_dir(q0)
        bend = 1 if q0[1] >= 0 else -1
        rng = self.ranges()
        r2 = list(rng)
        r2[1] = (max(rng[1][0], MIN_BEND), rng[1][1]) if bend > 0 else (rng[1][0], min(rng[1][1], -MIN_BEND))
        # waypoints: from below, overshoot HEIGHT_OVER mm, then settle down onto the height
        legs = [z_goal + HEIGHT_OVER, z_goal] if z_goal > z0 - 0.5 else [z_goal]
        path, z_from = [], z0
        for z_to in legs:
            dist = abs(z_to - z_from)
            n = max(2, math.ceil(max(0.5, 1.5 * dist / HEIGHT_SPEED) / 0.02))
            for i in range(1, n + 1):
                f = (1 - math.cos(math.pi * i / n)) / 2
                q = k.ik_exact((x, z_from + (z_to - z_from) * f), phi, bend, r2)
                if q is None or (path and max(abs(a - b) for a, b in zip(q, path[-1])) > 5):
                    self.ik(f"Độ cao {slot} ({z_goal:.0f} mm): không tới được ở tầm với {x:.0f} mm mà vẫn giữ "
                            "đầu hút song song", True)
                    return
                path.append(q)
            z_from = z_to
        blend = min(10, len(path))  # ease from where the arm really is into the exact path
        for i in range(blend):
            w = (i + 1) / blend
            path[i] = [q0[j] + (path[i][j] - q0[j]) * w for j in range(3)]
        state = {"i": 0, "prev": q0}

        def step():
            i = state["i"]
            q = path[i]
            last = i == len(path) - 1
            self.set_arm(q, not last, 0.0, None if last else self._servo_vel(state["prev"], q, 0.02))
            state["prev"] = q
            state["i"] += 1
            if last:
                self.stop_lift()
                self.z_lock = z_goal
                self.ik(f"Độ cao {slot}: đầu hút ở {z_goal:.0f} mm, tầm với {x:.0f} mm · ra/vào giữ nguyên "
                        "độ cao này (đẩy cần lên/xuống, Y hoặc X là bỏ giữ)")

        self.ik(f"Về độ cao {slot}: {z0:.0f} → {z_goal:.0f} mm…")
        self.side.target = (x, z_goal)
        self.lift_timer = QTimer(self, interval=20, timeout=step)
        self.lift_timer.setTimerType(Qt.PreciseTimer)
        self.lift_timer.start()
        step()

    def go_default(self):
        """Tool pointing straight down (parallel to the floor), tip as high as the joint limits
        and the working band allow. Base and J5 stay where they are."""
        if not self.ready():
            return
        self.stop_lift()
        self._pad_finish(send_final=False)
        lo, hi = self.z_band()
        r = k.default_pose(self.ranges(), 180.0, self.default_reach.value(), lo, hi)
        if r is None:
            self.ik("Không có tư thế nào giữ đầu hút song song mặt đất trong vùng làm việc này", True)
            return
        q, (x, z) = r
        self.side.target = (x, z)
        self.set_arm(q, False)
        self.ik(f"Mặc định: đầu hút song song mặt đất, cao {z:.0f} mm, tầm với {x:.0f} mm")

    def go_safe(self):
        """Fold back safely to the default pose, from anywhere (also from a stuck, stretched-out
        arm). Joint-space path in two stages, so the tip never dips towards the table:
        first the joint that lifts the arm (the shoulder if it leans further than in the default
        pose, else J3), then the other. The wrist keeps the tool turning smoothly towards
        straight down the whole way. Streamed at SAFE_SPEED like a slow, steady drag."""
        if not self.ready():
            return
        self.stop_lift()
        self._pad_finish(send_final=False)
        lo, hi = self.z_band()
        rng = self.ranges()
        saved = self.s.get("safe_pose")
        if saved:  # the pose the user set as safe (servo angles), kept inside today's limits
            q1 = [max(r[0], min(r[1], v)) for r, v in zip(rng, self.cal.tilts(saved))]
        else:
            r = k.default_pose(rng, 180.0, self.default_reach.value(), lo, hi)
            if r is None:
                self.ik("Không tính được tư thế an toàn trong vùng làm việc này", True)
                return
            q1 = r[0]
        q0 = self.pose()
        r3 = self.ranges()[2]
        shoulder_first = abs(q0[0]) > abs(q1[0])
        mid = [q1[0], q0[1]] if shoulder_first else [q0[0], q1[1]]
        legs = [(q0[:2], mid), (mid, q1[:2])]
        steps = [max(abs(b[i] - a[i]) for i in range(2)) for a, b in legs]
        n_legs = [max(1, math.ceil(s / (SAFE_SPEED * 0.02))) for s in steps]
        total = sum(n_legs)
        phi0, phi1 = k.tool_dir(q0), k.tool_dir(q1)
        path, done = [], 0
        for (a, b), n in zip(legs, n_legs):
            for i in range(1, n + 1):
                f = i / n
                a1 = a[0] + (b[0] - a[0]) * f
                a2 = a[1] + (b[1] - a[1]) * f
                done += 1
                phi = phi0 + (phi1 - phi0) * done / total
                a3 = max(r3[0], min(r3[1], phi - k.TOOL_OFFSET - a1 - a2))
                path.append([a1, a2, a3])
        path[-1] = list(q1)
        state = {"i": 0, "prev": q0}

        def step():
            i = state["i"]
            q = path[i]
            vel = self._servo_vel(state["prev"], q, 0.02)
            last = i == len(path) - 1
            self.set_arm(q, not last, 0.0, None if last else vel)
            state["prev"] = q
            state["i"] += 1
            if last:
                self.stop_lift()
                p = k.chain(*q)[3]
                self.ik(f"Đã gập về vị trí an toàn: cao {p[1]:.0f} mm, tầm với {p[0]:.0f} mm")

        self.ik("Đang gập về vị trí an toàn…")
        self.side.target = None
        self.lift_timer = QTimer(self, interval=20, timeout=step)
        self.lift_timer.setTimerType(Qt.PreciseTimer)
        self.lift_timer.start()
        step()

    def set_safe_pose(self):
        """The arm's pose now (servo angles) becomes the safe pose that LB + RB + D-pad right goes to."""
        if not self.ready():
            return
        sv = [round(self.angle_of(n), 1) for n in k.ARM]
        p = k.chain(*self.pose())[3]
        if not self.confirm(f"Lấy tư thế hiện tại làm vị trí an toàn?\n(vai {sv[0]}°, khuỷu {sv[1]}°, cổ tay "
                            f"{sv[2]}° · đầu hút cao {p[1]:.0f} mm, tầm với {p[0]:.0f} mm)\n"
                            "LB + RB + D-pad → và nút Gập an toàn sẽ về thẳng đây."):
            return
        self.s["safe_pose"] = sv
        cfg.save_app(self.s)
        self.ik(f"Đã lưu vị trí an toàn: cao {p[1]:.0f} mm, tầm với {p[0]:.0f} mm (LB + RB + D-pad → về đây)")

    def _default_reach_changed(self, v):
        self._set("default_reach", v)

    def stop_all(self):
        if self.master.on:
            self.master.exit()
            self._master_ui()
        if hasattr(self, "auto"):
            self.auto.abort()
        self.stop_lift()
        self._pad_finish(send_final=False)
        self.send("X")
        self.send("P")  # the arm stops short of the last target: show where it really is

    # ---------- wrist calibration ----------

    def _trim_nudge(self, d):
        j = self.joints.get("wrist")
        if j is None or not self.connected:
            return
        self.nudge(j, d)

    def _trim_set(self):
        if not self.arm_ready():
            return
        cur = k.tool_dir(self.pose())
        target = 180.0 if abs(cur - 180) <= abs(cur - 90) else 90.0
        s = self.cal.sign("wrist")
        q = self.pose()
        pt = self._cal_point(q[0] + q[1])
        nxt = round(pt[1] - (target - cur) * s * self.cal.gain("wrist"), 2)
        if abs(nxt) > 15:
            QMessageBox.warning(self, "Wrist", f"Lệch {nxt:.1f}° là quá nhiều để bù. Kiểm tra lại Home hoặc chiều wrist.")
            self._cal_drop_unused(pt)
            return
        lab = "chúi thẳng xuống" if target == 180 else "nằm ngang"
        if not self.confirm(f"Đầu hút thật đang {lab}, song song mặt đất? Ghi nhớ wrist "
                            f"{self.angle_of('wrist'):.1f}° là góc đó (bù {nxt:+.1f}°)."):
            self._cal_drop_unused(pt)
            return
        pt[1] = nxt
        cfg.save_app(self.s)
        self.draw()
        self.draw_workspace()
        self.ik(f"Wrist: đã đặt {self.angle_of('wrist'):.1f}° = {lab}")

    def _pad_trim_step(self, d, tapped, dt):
        """D-pad up/down: turn the suction tool on the real arm until it
        really points straight down; the app takes that as "parallel" from then on (wrist trim,
        saved). Up = tool bottom out, away from the base; down = in, towards the base.
        A tap turns PAD_TRIM_TAP; held, it keeps turning at PAD_TRIM_SPEED after PAD_TRIM_REPEAT.
        Only the wrist moves; the arm keeps its pose."""
        if d == 0 or not self.arm_ready() or not self.connected:
            if self.pad_trim is not None:
                self.pad_trim = None
                self.joints["wrist"].dragging = False
                if self.pad_arm is None:  # stop the wrist right there
                    w = round(self.cal.servos(self.pose_trim)[2], 2)
                    self.send(f"JS * * {w:.2f}:0")
                self.trim_save.start()
            return
        if self.pad_trim is None:
            self.pose_trim = self.pose()  # tilts to hold while the trim changes
            # the calibration point for this pose (new one if none is near)
            self.trim_pt = self._cal_point(self.pose_trim[0] + self.pose_trim[1])
            self.pad_trim = self.trim_pt[1]
            self.trim_t0 = time.monotonic()
        held = time.monotonic() - self.trim_t0 >= PAD_TRIM_REPEAT
        step = PAD_TRIM_TAP if tapped else PAD_TRIM_SPEED * dt if held else 0.0
        if step == 0:
            return
        rate = d * (PAD_TRIM_SPEED if held else 0.0)  # deg/s of tool turn, + = out (the board's speed hint)
        s = self.cal.sign("wrist")
        nxt = max(-15.0, min(15.0, self.pad_trim - d * step * s))
        if nxt == self.pad_trim:
            return
        self.pad_trim = nxt
        self.trim_pt[1] = round(nxt, 3)
        if self.pad_arm is not None:
            return  # the left stick's stream already sends the wrist with the new trim
        j = self.joints["wrist"]
        j.dragging = True
        w = round(self.cal.servos(self.pose_trim)[2], 2)
        self.show_preview(j, w, redraw=False)
        if time.monotonic() - self.pad_last_send >= PAD_SEND:
            self.send(f"JS * * {w:.2f}:{-rate * s:.1f}")
            j.deg = w
            self.pad_last_send = time.monotonic()
        self.ik(f"Tay cầm: chỉnh góc đầu hút · bù wrist {nxt:+.1f}° (thả nút là tự lưu)")
        self.draw()

    def _cal_point(self, a12):
        """The wrist calibration point for a pose with forearm direction a12 (= a1 + a2): an
        existing one within CAL_NEAR deg, else a new one starting at the correction the pose has
        now (so nothing moves when it is created)."""
        pts = self.cal.wrist_pts
        near = min(pts, key=lambda p: abs(p[0] - a12), default=None)
        if near is not None and abs(near[0] - a12) <= CAL_NEAR:
            return near
        pt = [round(a12, 1), round(self.cal.trim_at(a12), 3)]
        pts.append(pt)
        pts.sort()
        return pt

    def _cal_drop_unused(self, pt):
        """A point made for a calibration that was then cancelled: remove it again (it holds the
        same value as before, so nothing changes)."""
        if pt in self.cal.wrist_pts and len(self.cal.wrist_pts) > 1:
            others = [p for p in self.cal.wrist_pts if p is not pt]
            saved = self.cal.wrist_pts[:]
            self.cal.wrist_pts[:] = others
            if abs(self.cal.trim_at(pt[0]) - pt[1]) > 1e-6:  # it did matter: keep it
                self.cal.wrist_pts[:] = saved

    def _trim_saved(self):
        cfg.save_app(self.s)
        self.draw()
        self.draw_workspace()
        n = len(self.cal.wrist_pts)
        pt = getattr(self, "trim_pt", None)
        self.ik(f"Đã lưu hiệu chỉnh đầu hút cho tư thế này (bù wrist {pt[1]:+.1f}°) · "
                f"{n} tư thế đã hiệu chỉnh, giữa các tư thế app tự nội suy" if pt else "Đã lưu")

    def _trim_clear(self):
        if not self.cal.trim.get("wrist") and not self.cal.wrist_pts:
            return
        if self.confirm("Bỏ mọi hiệu chỉnh wrist (mọi tư thế), quay về góc tính từ Home?"):
            self.cal.trim.pop("wrist", None)
            self.cal.wrist_pts.clear()
            cfg.save_app(self.s)
            self.draw()
            self.draw_workspace()

    # ---------- new wrist servo ----------

    def _wrist_for_down(self):
        """Wrist servo angle that points the tool straight down with the arm as it is now,
        by today's calibration."""
        q = self.pose()
        return self.cal.servos([q[0], q[1], 180.0 - k.TOOL_OFFSET - q[0] - q[1]])[2]

    def _swap_mount(self):
        if not self.ready():
            return
        j = self.joints["wrist"]
        w = self._wrist_for_down()
        wc = round(j.clamp(w), 1)
        extra = f" (giới hạn hiện tại; đúng ra là {w:.1f}°)" if abs(wc - w) > 0.05 else ""
        if not self.confirm(f"Khâu cổ tay đã THÁO khỏi bánh răng servo chưa?\n\nServo cổ tay sẽ quay tới "
                            f"{wc:.1f}°{extra}. Sau đó lắp khâu vào sao cho đầu hút chúi thẳng xuống."):
            return
        self.stop_lift()
        self._pad_finish(send_final=False)
        self.show_preview(j, wc)
        j.pending = wc
        self.flush(j)
        self.ik(f"Servo cổ tay ở {wc:.1f}°: lắp khâu cho đầu hút chúi thẳng xuống, rồi làm bước ②")

    def _swap_save(self):
        if not self.ready():
            return
        actual = self.angle_of("wrist")
        delta = round(actual - self._wrist_for_down(), 1)
        if abs(delta) < 0.1:
            self.ik("Cổ tay đã khớp với hiệu chỉnh, không cần đổi gì")
            return
        j = self.joints["wrist"]
        new_up = round(self.cal.upright["wrist"] + delta, 1)
        lo, hi = round(max(0.0, j.lo + delta), 1), round(min(180.0, j.hi + delta), 1)
        safe = self.s.get("safe_pose")
        if not self.confirm(
                f"Servo mới lệch {delta:+.1f}° so với servo cũ. Dời theo độ lệch đó:\n"
                f"• Home cổ tay: {self.cal.upright['wrist']:g}° → {new_up:g}°\n"
                f"• Giới hạn cổ tay: {j.lo:g}…{j.hi:g}° → {lo:g}…{hi:g}°\n"
                + (f"• Vị trí an toàn cổ tay: {safe[2]:g}° → {safe[2] + delta:.1f}°\n" if safe else "")
                + "Hiệu chỉnh từng tư thế giữ nguyên. Lưu?"):
            return
        self.cal.upright["wrist"] = new_up
        if safe:
            safe[2] = round(safe[2] + delta, 1)
        cfg.save_app(self.s)
        self.send(f"SETHOME 2 {new_up:g}")
        if lo < hi:
            self.send(f"LIM 2 {lo:g} {hi:g}")
        self.draw()
        self.draw_workspace()
        self.ik(f"Đã lưu servo cổ tay mới (lệch {delta:+.1f}°). Giờ làm bước ③: đặt giới hạn an toàn hai phía")

    def _swap_limit(self, side):
        """side -1: the wrist is at the low-angle end of its free travel; +1: the high end."""
        if not self.ready():
            return
        j = self.joints["wrist"]
        cur = self.angle_of("wrist")
        m = self.swap_margin.value()
        lo, hi = (round(cur + m, 1), j.hi) if side < 0 else (j.lo, round(cur - m, 1))
        lo, hi = max(0.0, lo), min(180.0, hi)
        if hi - lo < 10:
            QMessageBox.warning(self, "Giới hạn", f"Khoảng {lo:g}…{hi:g}° quá hẹp. Kiểm tra lại phía kia "
                                                  "hoặc giảm dự phòng.")
            return
        if not self.confirm(f"Cổ tay đang ở {cur:.1f}° là chỗ khâu chạm (phía góc {'nhỏ' if side < 0 else 'lớn'}).\n"
                            f"Giới hạn mới (đã lùi {m:g}°): {lo:g}° → {hi:g}°. Lưu vào board?"):
            return
        self.send(f"LIM 2 {lo:g} {hi:g}")
        back = lo if side < 0 else hi  # step off the stop, inside the new range
        self.show_preview(j, back)
        j.pending = back
        self.flush(j)
        self.ik(f"Giới hạn cổ tay: {lo:g}° → {hi:g}° (board không bao giờ lệnh ra ngoài)")

    # ---------- home / reach ----------

    def new_home(self, name, d):
        if name not in self.cal.upright:
            return
        self.cal.upright[name] = d
        cfg.save_app(self.s)
        self.ik("Đã lưu Home")
        self.draw()
        self.draw_workspace()

    def new_reach(self, name, d):
        if name not in self.cal.upright:
            return
        self.cal.upright[name] = d - 90 * self.cal.sign("shoulder") * self.cal.gain("shoulder") if name == "shoulder" else d
        cfg.save_app(self.s)
        self.ik("Đã lưu tư thế Vươn xa")
        self.draw()
        self.draw_workspace()

    # ---------- pump ----------

    def show_pump(self, on):
        self.carrying = on
        self.pump_state.setText("ĐANG BẬT" if on else "tắt")
        self.pump_state.setStyleSheet(f"font-weight:700; color: {theme.tokens()['pump' if on else 'muted']}")
        set_on(self.pump_on, on)

    # ---------- base (NEMA) ----------

    def _jog(self, direction):
        j = self.joints.get("base")
        if not self.connected or j is None:
            return
        self.jogging = True
        self.send(f"B {j.hi if direction * self.cal.sign('base') > 0 else j.lo:g}")

    def _jog_stop(self):
        if getattr(self, "jogging", False):
            self.jogging = False
            self.send("BX")

    def _speed_edited(self):
        v = self.base_speed.value()
        if v != self.last_speed_sent and self.connected:  # every BSPEED writes the board's flash
            self.last_speed_sent = v
            self.send(f"BSPEED {v}")

    def _bfix(self):
        try:
            c = float(self.fix_cmd.text().replace(",", "."))
            r = float(self.fix_real.text().replace(",", "."))
        except ValueError:
            c = r = 0
        if not (abs(c) >= 1 and abs(r) >= 1):
            QMessageBox.information(self, "Hệ số bước", "Nhập cả hai góc (ít nhất 1°).")
            return
        if self.confirm(f"Lệnh {c:g}° mà đế quay {r:g}° → đổi hệ số bước ×{c / r:.3f}?"):
            self.send(f"BFIX {c:g} {r:g}")

    # ---------- gamepad ----------

    def _db_edited(self):
        for i, b in enumerate(self.deadband):
            v = round(b.value(), 2)
            if v != self.last_db_sent[i] and self.connected:  # every DB writes the board's flash
                self.last_db_sent[i] = v
                self.send(f"DB {i} {v:.2f}")

    def _pad_set(self, key, v):
        self.s["pad"][key] = v
        cfg.save_app(self.s)

    def _pad_enable(self, on):
        self._pad_set("enabled", on)
        if not on:
            self._pad_finish()

    def _pad_finish(self, send_final=True):
        """End whatever the pad was moving. send_final: settle on a normal J command."""
        self.pad_v = dict.fromkeys(self.pad_v, 0.0)
        self.pad_lv, self.pad_lifting = 0.0, False
        if self.pad_arm is not None:
            for n in k.ARM:
                self.joints[n].dragging = False
            if send_final and self.connected:
                self.send("J " + " ".join(f"{self.angle_of(n):.1f}" for n in k.ARM))
            self.pad_arm = None
        if self.pad_wservo is not None:
            j = self.joints.get("wrist")
            if j:
                j.dragging = False
            self.pad_wservo = None
        if self.pad_j5 is not None:
            j = self.joints.get("gripper")
            if j:
                j.dragging = False
            self.pad_j5 = None
        if self.pad_base is not None:
            j = self.joints.get("base")
            if j:
                j.dragging = False
                j.pending = None
                if send_final:  # brake and stay where it got to, never turn back
                    self.send("BX")
            self.pad_base = None

    def _pad_tick(self):
        now = time.monotonic()
        dt = min(0.05, now - self.pad_t)
        self.pad_t = now
        st = self.pad_source()
        was, was_name = self.pad_state.connected, self.pad_state.name
        self.pad_state = st
        if st.connected != was or st.name != was_name:
            self.pad_state_l.setText(f"đã kết nối {st.name}".rstrip() if st.connected else "chưa thấy tay cầm")
            set_obj(self.pad_state_l, "good" if st.connected else "note")
            self.pad_label.setText(f"Tay cầm {st.name}: đã kết nối" if st.connected else "Tay cầm: chưa thấy")
            set_obj(self.pad_label, "statusOn" if st.connected else "status")
            if was and not st.connected and (self.pad_arm or self.pad_base or self.pad_j5 is not None):
                self._pad_finish(send_final=False)
                self.send("X")  # pad lost mid-move: stop where we are
                self.ik("Mất tay cầm: đã dừng tay máy", True)
            if was and not st.connected and self.carrying and not self.master.on and self.pad_on.isChecked():
                self.send("U0")  # pad lost while holding a part: suction off (master mode: the master's switch owns it)
                self.ik("Mất tay cầm: đã tắt hút", True)
        if self.master.on:  # master mode: the pad works on what the master arm does not drive
            if st.connected and self.pad_on.isChecked() and self.connected:
                self._pad_with_master(st, dt)
            elif self.pad_base is not None or self.pad_j5 is not None:
                self._pad_finish()
            return
        if not st.connected or not self.pad_on.isChecked() or not self.connected:
            if self.pad_arm or self.pad_base or self.pad_j5 is not None:
                self._pad_finish()
            return

        # buttons fire once per press
        p = st.pressed
        if "back" in p:
            self.stop_all()
            self.ik("Tay cầm: DỪNG")
            return
        if "a" in p:
            self.send("U1")
        if "b" in p:
            self.send("U0")
        if "start" in p:  # Menu: the stable pose (tool parallel to the floor, high up)
            self._pad_finish(send_final=False)
            self.go_default()
        both = {"lb", "rb"} <= st.held  # LB + RB held together: D-pad left/right = Home / safe pose
        if both and "right" in p:  # to the safe pose (also gets a stuck, stretched arm back)
            self.go_safe()
        if both and "left" in p:  # Home (arm straight up)
            self._pad_finish(send_final=False)
            self.send("H")
            self.at_home = True
        if "ls" in p:  # stick clicks: height presets 1 and 2
            self.go_height(1)
        if "rs" in p:
            self.go_height(2)
        rt_down = st.rt > 0.6
        if rt_down and not self.pad_rt_was:  # RT pressed: straight down PAD_DROP mm, fast
            self.drop(PAD_DROP)
        self.pad_rt_was = rt_down

        busy = self.drag_mode is not None or self.lift_timer is not None
        # Turning J5 with the D-pad, a thumb easily touches up/down too: that must not turn (and
        # save) the tool calibration, so up/down is dead until the whole D-pad has been let go.
        if st.held & {"left", "right"}:
            self.pad_trim_block = True
        elif not st.held & {"up", "down"}:
            self.pad_trim_block = False
        block = busy or self.pad_trim_block
        trim_dir = 0 if block else ("up" in st.held) - ("down" in st.held)
        self._pad_trim_step(trim_dir, not block and bool(st.pressed & {"up", "down"}), dt)
        # Fast by default; LT held = each part at its own fixed slow speed (PAD_SLOW) for fine work.
        slow = st.lt > 0.3
        lvl = "CHẬM (LT)" if slow else "nhanh"
        if self.pad_level_l.text() != lvl:
            self.pad_level_l.setText(lvl)
        tip = PAD_SLOW["tip"] if slow else self.pad_tip.value()
        raw = {
            "x": gp.expo(st.lx, PAD_EXPO) * tip,
            "z": gp.expo(st.ly, PAD_EXPO) * tip,
            "b": gp.expo(st.rx) * (PAD_SLOW["base"] if slow else self.pad_basev.value()),
            "j5": self._pad_j5_dir(st) * (PAD_SLOW["j5"] if slow else self.s["pad"]["j5_speed"]),
            # free mode: right stick up turns the tool towards forward (smaller direction angle)
            "phi": -gp.expo(st.ry) * (PAD_SLOW["phi"] if slow else PAD_TOOL_SPEED) if self.pad_free else 0.0,
        }
        # Y held: straight up; X held: slowly straight down (tool parallel). Let go: stops.
        lift = ("y" in st.held) - ("x" in st.held)
        if lift:
            raw["x"] = 0.0
            if lift > 0:
                raw["z"] = PAD_SLOW["lift_up"] if slow else PAD_LIFT_UP
            else:
                raw["z"] = -(PAD_SLOW["lift_down"] if slow else PAD_LIFT_DOWN)
        if self.carrying:  # holding a part: gentler, mostly on the base
            raw["x"] *= CARRY_ARM
            raw["z"] *= CARRY_ARM
            raw["b"] *= CARRY_BASE
        # At Home (upright): the first push of the left stick down goes to the safe pose instead
        if self.at_home and not busy:
            if raw["z"] < 0 and abs(st.ly) > abs(st.lx):
                self.at_home = False
                self.go_safe()
                return
            if raw["x"] or raw["z"] or lift:
                self.at_home = False
        # RT wrist mode: the left stick's left/right turns only the wrist (right = tool outwards)
        raw["w"] = 0.0
        if self.pad_wrist:
            raw["w"] = gp.expo(st.lx) * (PAD_SLOW["wrist"] if slow else PAD_WRIST_SPEED)
            raw["x"] = raw["z"] = 0.0
            lift = 0
        self._pad_hop(raw, slow and not busy, lift)
        if busy:
            raw["x"] = raw["z"] = raw["j5"] = raw["phi"] = raw["w"] = 0.0
        # Speeds ease in (PAD_SMOOTH) and out (PAD_BRAKE, quicker): pushing a stick accelerates
        # gently, letting go stops almost at once, so a light nudge only moves a little.
        a_in = 1 - math.exp(-dt / PAD_SMOOTH)
        a_out = 1 - math.exp(-dt / PAD_BRAKE)
        v = self.pad_v
        # Y/X: an S-curve (two easing stages), so the lift starts and stops without a kick
        if lift:
            self.pad_lifting = True
        if self.pad_lifting:
            r = raw.pop("z")
            for stage in ("lift1", "z"):
                cur = self.pad_lv if stage == "lift1" else v["z"]
                slowing = abs(r) < abs(cur) or r * cur < 0
                cur += (r - cur) * (1 - math.exp(-dt / (PAD_LIFT_OUT if slowing else PAD_LIFT_IN)))
                if r == 0 and abs(cur) < 0.2:
                    cur = 0.0
                if stage == "lift1":
                    self.pad_lv = r = cur
                else:
                    v["z"] = cur
            if not lift and self.pad_lv == 0 and v["z"] == 0:
                self.pad_lifting = False
        for key, r in raw.items():
            slowing = abs(r) < abs(v[key]) or r * v[key] < 0
            v[key] += (r - v[key]) * (a_out if slowing else a_in)
            if r == 0 and abs(v[key]) < PAD_STILL[key]:
                v[key] = 0.0
        if raw["b"] == 0:
            v["b"] = 0.0  # base: brake at once on release (BX); its own deceleration is the ease-out
        self._pad_arm_step(v["x"], v["z"], dt, busy, v["phi"])
        self._pad_base_step(v["b"] * self.cal.sign("base"), dt)
        self._pad_j5_step(raw["j5"] * self.cal.sign("gripper"), dt)
        self._pad_wrist_step(-v["w"] * self.cal.sign("wrist"), dt, busy)

    def _pad_with_master(self, st, dt):
        """Master mode: the master arm drives shoulder/elbow/wrist (and the base / J5 if switched on in
        MASTER). The pad keeps what does not fight it: right stick = base, D-pad left/right or LB/RB = J5 (each only while
        the master does not drive it), A/B = suck/release, LT = slow, View = STOP (ends master mode).
        Everything that moves the arm itself (left stick, Y/X, RT, D-pad up/down, Menu, stick clicks) is ignored."""
        p = st.pressed
        if "back" in p:
            self.stop_all()
            self.ik("Tay cầm: DỪNG (đã tắt tay master)")
            return
        if "a" in p:
            self.send("U1")
        if "b" in p:
            self.send("U0")
        slow = st.lt > 0.3
        lvl = "CHẬM (LT)" if slow else "nhanh"
        if self.pad_level_l.text() != lvl:
            self.pad_level_l.setText(lvl)
        use = self.master.use
        raw = {
            "b": 0.0 if "base" in use else gp.expo(st.rx) * (PAD_SLOW["base"] if slow else self.pad_basev.value()),
            "j5": 0.0 if "gripper" in use else
            self._pad_j5_dir(st) * (PAD_SLOW["j5"] if slow else self.s["pad"]["j5_speed"]),
        }
        if self.carrying:
            raw["b"] *= CARRY_BASE
        a_in = 1 - math.exp(-dt / PAD_SMOOTH)
        a_out = 1 - math.exp(-dt / PAD_BRAKE)
        v = self.pad_v
        for key, r in raw.items():
            slowing = abs(r) < abs(v[key]) or r * v[key] < 0
            v[key] += (r - v[key]) * (a_out if slowing else a_in)
            if r == 0 and abs(v[key]) < PAD_STILL[key]:
                v[key] = 0.0
        if raw["b"] == 0:
            v["b"] = 0.0  # base: brake at once on release (BX)
        self._pad_base_step(v["b"] * self.cal.sign("base"), dt)
        self._pad_j5_step(raw["j5"] * self.cal.sign("gripper"), dt)

    def _pad_wrist_step(self, v, dt, busy):
        """RT wrist mode: only the wrist servo turns, at v deg/s (servo degrees)."""
        j = self.joints.get("wrist")
        if j is None or v == 0 or busy or self.pad_arm is not None:
            if self.pad_wservo is not None and j is not None:
                j.dragging = False
                self.send(f"JS * * {self.pad_wservo:.2f}:0")  # stop right there
                self.pad_wservo = None
            return
        if self.pad_wservo is None:
            self.pad_wservo = self.angle_of("wrist")
        nxt = j.clamp(self.pad_wservo + v * dt)
        if nxt == self.pad_wservo:  # at a limit
            return
        self.pad_wservo = nxt
        j.dragging = True
        d = round(nxt, 2)
        self.show_preview(j, d)
        if time.monotonic() - self.pad_last_send >= PAD_SEND:
            at_end = nxt in (j.lo, j.hi)
            self.send(f"JS * * {d:.2f}:{0 if at_end else v:.1f}")
            j.deg = d
            self.pad_last_send = time.monotonic()
        self.ik(f"Tay cầm: cổ tay {d:.1f}° (RT để thoát)")

    def _pad_hop(self, raw, slow, lift):
        """LT held, stick in/out (no up/down asked): first lift the tip hop_mm above where it
        was, at the slow lift speed, so the tool clears what is under it while the joints take
        up their play. Once per height: further in/out flicks do not lift again until the user
        moves up or down (stick, Y or X) or lets go of LT. Never lowers by itself."""
        if lift or raw["z"] != 0:
            self.z_lock = None  # moving up or down by hand: no longer at a height preset
        h = 0 if self.z_lock is not None else self.pad_hop.value()  # at a preset: never lift off it
        if not slow or h <= 0 or lift or raw["z"] != 0 or not self.arm_ready():
            if not slow or lift or raw["z"] != 0:
                self.hop_ref = None
            return
        if raw["x"] != 0 and self.hop_ref is None:
            self.hop_ref = self.pad_arm["z"] if self.pad_arm is not None else k.chain(*self.pose())[3][1]
        if self.hop_ref is not None:
            z = self.pad_arm["z"] if self.pad_arm is not None else k.chain(*self.pose())[3][1]
            left = min(self.hop_ref + h, self.z_band()[1]) - z
            if left > 0.1:  # fast, easing off as it arrives so it does not overshoot
                raw["z"] = min(PAD_HOP_SPEED, max(5.0, left / 0.06))

    def _pad_arm_step(self, vx, vz, dt, busy, vphi=0.0):
        coasting = self.pad_arm is not None and any(self.pad_arm.get("V", (0.0, 0.0)))
        if busy or not self.arm_ready() or (vx == 0 and vz == 0 and vphi == 0 and not coasting):
            if self.pad_arm is not None:
                self._pad_finish_arm()
            return
        if self.pad_arm is None:
            q = self.pose()
            tip = k.chain(*q)[3]
            # free mode (RT): keep whatever angle the tool has; parallel mode: the chosen direction
            # the pad always keeps the tool parallel (180 also when the box says "free")
            want = k.tool_dir(q) if self.pad_free else (180.0 if self.wanted_phi() is None else self.wanted_phi())
            # phi starts at the tool's current direction and turns towards the chosen one at
            # PAD_TURN deg/s, so a tool that is not yet pointing down swings round smoothly.
            self.pad_arm = {"q": q, "x": tip[0], "z": tip[1], "want": want,
                            "phi": None if want is None else k.tool_dir(q)}
            self.stop_lift()
        a = self.pad_arm
        if self.pad_free and a["want"] is not None:  # right stick turns the tool
            a["want"] = max(0.0, min(270.0, a["want"] + vphi * dt))
        phi = a["phi"]
        if a["want"] is not None:
            turn = (PAD_TOOL_SPEED if self.pad_free else PAD_TURN) * dt  # free mode: the right stick's speed
            phi += max(-turn, min(turn, a["want"] - phi))
        lo, hi = self.z_band()
        x0, z0 = a["x"], a["z"]
        pushed = vx != 0 or vz != 0
        vx, vz = self._pad_sync(a, vx, vz, dt)
        if vx == 0 and vz == 0 and phi == a["phi"]:
            if pushed and a.get("V") == (0.0, 0.0):  # braked to a stop at a limit, stick still pushed
                self._pad_hold()
                self.ik(f"Tay cầm: tới giới hạn tầm với ở ({x0:.0f}, {z0:.0f}) mm", True)
            elif vphi == 0:
                self._pad_finish_arm()
            return
        # Straight-line moves: the target follows the stick exactly (x = in/out, z = up/down) and
        # the tool keeps its direction exactly (no lean allowance), so the wrist never tucks or
        # flares. A step that cannot keep both is not taken: the arm stops at that limit instead
        # of sliding off the line. Pushing diagonally into a limit still moves the free axis.
        steps = [(x0 + vx * dt, min(hi, max(lo, z0 + vz * dt)))]
        if vx and vz:
            steps += [(x0 + vx * dt, z0), (x0, min(hi, max(lo, z0 + vz * dt)))]
        if phi != a["phi"]:
            steps.append((x0, z0))  # still turning the tool round: at least turn in place
        if vz and not vx and abs(steps[0][1] - z0) < 1e-9:  # only pushing past the height band
            self._pad_hold()
            self.ik(f"Tay cầm: đã ở {'cao' if vz > 0 else 'thấp'} nhất của vùng làm việc ({z0:.0f} mm)", True)
            return
        # Each joint may move at most PAD_JOINT_SPEED this tick: big re-orientations are spread
        # over many commands instead of one jump.
        m = PAD_JOINT_SPEED * dt
        a2 = a["q"][1]
        if abs(a2) < MIN_BEND and phi is not None and self._pad_unbend(a, steps, phi, lo):
            return
        rng = [(max(r[0], min(r[1], qi - m)), min(r[1], max(r[0], qi + m))) for r, qi in zip(self.ranges(), a["q"])]
        # Never straighten J3 further than MIN_BEND (or than it already is): a fully stretched arm
        # cannot be pulled back by small steps and gets stuck. Costs only ~1 mm of reach.
        lo2, hi2 = rng[1]
        if a2 >= 0:
            lo2 = max(lo2, min(MIN_BEND, a2))
        else:
            hi2 = min(hi2, max(-MIN_BEND, a2))
        rng[1] = (lo2, max(lo2, hi2))
        bend = 1 if a2 >= 0 else -1
        for gx, gz in steps:
            if phi is None:
                q, miss = k.solve_ik((gx, gz), 3, None, a["q"], rng)
                ok = miss <= PAD_LINE_TOL
            elif (q := k.ik_exact((gx, gz), phi, bend, rng)) is not None:
                ok = True  # exact: no search noise, so slow moves give smooth joint speeds
            else:
                q, miss = k.solve_ik_phi((gx, gz), phi, a["q"], rng, lo, 0, local=True)
                ok = miss <= PAD_LINE_TOL and abs(k.tool_dir(q) - phi) <= 0.2
            if ok:
                a["held"] = False
                qs = self._pad_wrist_delay(a, q)  # before a["q"] moves on: the history starts there
                if phi != a["phi"]:  # turning the tool straight too: only the line's own share counts
                    a["qd"] = a.get("ql")
                else:
                    a["qd"] = [(q[i] - a["q"][i]) / dt * self.cal.gain(n) for i, n in enumerate(k.ARM)] if dt > 0 else None
                a["q"], a["x"], a["z"], a["phi"] = q, gx, gz, phi  # the ideal line, so errors never add up
                vel = self._servo_vel(a.get("sent", a["q"]), qs, dt)
                a["sent"] = qs
                self.side.target = None
                self.set_arm(qs, True, PAD_SEND, vel)
                self.ik(f"Tay cầm: đầu hút ({gx:.0f}, {gz:.0f}) mm · đầu hút "
                        + ("song song mặt đất" if phi == 180 else f"{phi:.0f}°"))
                return
        if self.pad_free and phi != a["phi"]:
            # free mode: the tool cannot turn further here, so stop turning (the tip stays put)
            a["want"] = a["phi"]
            self._pad_hold()
            self.ik(f"Tay cầm: đầu hút không xoay thêm được ở đây ({a['phi']:.0f}°)", True)
            return
        if phi is not None and phi != a["want"]:
            # The tool is not parallel yet and cannot get there where it is: move (speed-capped)
            # to the nearest point where it can, then carry on in straight lines from there.
            q, _ = k.solve_ik_phi((x0, z0), phi, a["q"], rng, lo, 0, local=True)
            tip = k.chain(*q)[3]
            vel = self._servo_vel(a["q"], q, dt)
            a["q"], a["x"], a["z"], a["phi"] = q, tip[0], min(hi, max(lo, tip[1])), phi
            a["held"] = False
            a["sent"] = q  # not a straight-line move: no wrist delay, start it afresh
            a.pop("whist", None)
            self.set_arm(q, True, PAD_SEND, vel)
            self.ik("Tay cầm: đang xoay đầu hút…" if self.pad_free else
                    "Tay cầm: đang đưa đầu hút về song song mặt đất…")
            return
        self._pad_hold()
        self.ik(f"Tay cầm: tới giới hạn tầm với ở ({x0:.0f}, {z0:.0f}) mm, không đi thẳng tiếp được", True)

    def _pad_wrist_delay(self, a, q):
        """What to send for ideal pose q: shoulder and elbow now, the wrist as it was pad wrist_lag_ms
        ago. The light wrist servo reacts sooner than the loaded shoulder and elbow; sent at the
        same moment, it turns first and the tool tips over before coming back to parallel. Held
        back by about their extra response time, all three really move together. The stop (stick
        released or a limit) sends the true pose, so the wrist finishes where it should."""
        now = time.monotonic()
        hist = a.setdefault("whist", [(now, a["q"][2])])
        hist.append((now, q[2]))
        lag = self.s["pad"].get("wrist_lag_ms", PAD_WRIST_LAG_MS) / 1000.0
        t = now - lag
        while len(hist) > 2 and hist[1][0] <= t:
            hist.pop(0)
        if lag <= 0 or t >= hist[-1][0]:
            w = q[2]
        elif t <= hist[0][0]:
            w = hist[0][1]
        else:
            (t0, w0), (t1, w1) = hist[0], hist[1]
            w = w0 + (w1 - w0) * (t - t0) / (t1 - t0) if t1 > t0 else w1
        return [q[0], q[1], w]

    def _pad_sync(self, a, vx, vz, dt):
        """Keep the joints in step. The board limits each servo's speed and acceleration
        (SERVO_LIMITS); a tip move that asks more of one joint than it can give makes that joint
        lag while the others run ahead (the wrist first, the loaded shoulder last), so a straight
        line turns into a scoop. So the tip speed is capped where the busiest joint reaches its
        top speed, and changes no faster than the busiest joint can accelerate: all joints speed
        up, cruise and slow down together, and the tip stays on the line on the real arm."""
        V = a.get("V", (0.0, 0.0))
        phi = a["phi"]
        if phi is None:
            a["V"] = (vx, vz)
            return vx, vz
        bend = 1 if a["q"][1] >= 0 else -1
        x0, z0 = a["x"], a["z"]
        q = k.ik_exact((x0, z0), phi, bend)
        qx = k.ik_exact((x0 + 0.5, z0), phi, bend)
        qz = k.ik_exact((x0, z0 + 0.5), phi, bend)
        if q is None or qx is None or qz is None:
            a["V"] = (vx, vz)
            return vx, vz
        gain = [self.cal.gain(n) for n in k.ARM]
        kx = [(b - c) / 0.5 * g for b, c, g in zip(qx, q, gain)]  # servo deg of each joint per mm of tip motion
        kz = [(b - c) / 0.5 * g for b, c, g in zip(qz, q, gain)]

        def rates(X, Z):
            return [kx[i] * X + kz[i] * Z for i in range(3)]

        s = 1.0
        carry = CARRY_ARM if self.carrying else 1.0  # holding a part: servos 10 % slower too
        for r, n in zip(rates(vx, vz), k.ARM):
            if abs(r) > 1e-9:
                # also under the per-tick joint step of _pad_arm_step (PAD_JOINT_SPEED): asking more
                # makes that step fail mid-move, the arm brakes to 0 and starts again (a jerk)
                cap = min(SYNC_VEL * SERVO_LIMITS[n][0] * carry, SYNC_STEP * PAD_JOINT_SPEED * self.cal.gain(n))
                s = min(s, cap / abs(r))
        vx, vz = vx * s, vz * s
        # before the acceleration limit below, so braking for a limit is as smooth as any other change
        vx, vz = self._pad_soft_limit(a, (vx, vz), kx, kz, dt)

        def turned(X, Z):  # deg/s the joints really turn this tick (deg per mm changes within it)
            qn = k.ik_exact((x0 + X * dt, z0 + Z * dt), phi, bend) if dt > 0 else None
            return rates(X, Z) if qn is None else [(b - c) / dt * g for b, c, g in zip(qn, q, gain)]

        # Compared with the joint speeds really sent last tick, not with last tick's mm/s at today's
        # deg per mm: towards the stretched arm deg per mm grows so fast that the elbow kept speeding
        # up while the tip was "braking", hit the limit at full speed and pulled the arm back in.
        p = a.get("qd")
        r0, r1 = turned(*V), turned(vx, vz)
        f_lo, f_hi = 0.0, 1.0
        for i, n in enumerate(k.ARM):
            acc = SERVO_LIMITS[n][1] * SYNC_ACC * carry * dt
            old, d = (r0[i] if p is None else p[i]), r1[i] - r0[i]
            if abs(d) > 1e-9:
                e1, e2 = (old - acc - r0[i]) / d, (old + acc - r0[i]) / d
                f_lo, f_hi = max(f_lo, min(e1, e2)), min(f_hi, max(e1, e2))
        # no value suits every joint: braking wins over holding the speed
        f = max(0.0, f_hi) if f_lo <= f_hi else min(1.0, f_lo)
        V = (V[0] + (vx - V[0]) * f, V[1] + (vz - V[1]) * f)
        # The joint rates per mm change along the path (more so near a folded arm), so also check
        # against the speeds actually sent last tick and scale down until every joint can follow.
        if p is not None:
            r = turned(*V)
            sig_hi, sig_lo = 1.0, 0.0
            for i, n in enumerate(k.ARM):
                acc = SERVO_LIMITS[n][1] * carry * dt
                if abs(r[i]) > 1e-9:
                    a1, b1 = (p[i] - acc) / r[i], (p[i] + acc) / r[i]
                    sig_lo, sig_hi = max(sig_lo, min(a1, b1)), min(sig_hi, max(a1, b1))
            if sig_lo <= sig_hi:
                sig = sig_hi
            else:  # cannot satisfy all: slow down as gently as the busiest joint allows
                sig = min(1.0, sig_lo)
            V = (V[0] * sig, V[1] * sig)
        if vx == 0 and vz == 0 and abs(V[0]) < 0.3 and abs(V[1]) < 0.3:
            V = (0.0, 0.0)
        a["V"] = V
        a["ql"] = turned(*V)
        return V

    def _pad_soft_limit(self, a, V, kx, kz, dt):
        """Brake before a limit instead of hitting it: for x and z separately, find how far the tip
        can still go that way (reach, joint ranges, J3 bend, height band) and cap the asked speed so
        the joints can stop in that distance. The distance is counted in degrees of each joint
        (rate <= sqrt(2 a left)), not in mm: near the stretched arm 1 mm takes more and more degrees,
        so a brake planned in mm reached the limit with the elbow still turning fast. A diagonal push
        still slides along a limit: only the blocked axis slows down. V = the asked (x, z) speed."""
        phi = a["phi"]
        bend = 1 if a["q"][1] >= 0 else -1
        r = list(self.ranges())
        lo2, hi2 = r[1]
        r[1] = (max(lo2, MIN_BEND), hi2) if bend > 0 else (lo2, min(hi2, -MIN_BEND))
        lo, hi = self.z_band()
        x0, z0 = a["x"], a["z"]

        def ok(x, z):
            return lo - 1e-6 <= z <= hi + 1e-6 and k.ik_exact((x, z), phi, bend, r) is not None

        if not ok(x0, z0):  # off the exact solution already (fallback region): leave it alone
            return V
        out = list(V)
        for i, (kk, v) in enumerate(((kx, V[0]), (kz, V[1]))):
            if abs(v) < 1e-6:
                continue
            u = 1.0 if v > 0 else -1.0
            # the board decelerates 10 % slower while carrying: brake for that
            acc = [SERVO_LIMITS[n][1] * SYNC_ACC * PAD_SOFT_ACC * (CARRY_ARM if self.carrying else 1.0)
                   for n in k.ARM]
            mm = min((acc[j] / abs(c) for j, c in enumerate(kk) if abs(c) > 1e-9), default=1e9)
            need = 1.5 * v * v / (2 * mm) + PAD_SOFT_MARGIN + abs(v) * 0.02  # look ahead (+1 tick)

            def at(d):
                return (x0 + u * d, z0) if i == 0 else (x0, z0 + u * d)

            if ok(*at(need)):
                continue
            d_lo, d_hi = 0.0, need
            for _ in range(10):  # largest free distance that way
                m = (d_lo + d_hi) / 2
                if ok(*at(m)):
                    d_lo = m
                else:
                    d_hi = m
            room = max(0.0, d_lo - PAD_SOFT_MARGIN)
            # degrees each joint still turns on the way there (in pieces: a joint may turn back)
            path = [k.ik_exact(at(room * m / 4), phi, bend, r) for m in range(5)]
            if any(q is None for q in path):
                out[i] = 0.0
                continue
            # Most degrees each joint may turn in this tick and still stop in what is left after it
            most = []
            for j, n in enumerate(k.ARM):
                left = sum(abs(q1[j] - q0[j]) for q0, q1 in zip(path, path[1:])) * self.cal.gain(n)
                ad = acc[j] * dt
                most.append((math.sqrt(ad * ad + 2 * acc[j] * left) - ad) * dt / self.cal.gain(n))

            def fits(c):
                q = k.ik_exact(at(min(room, c * dt)), phi, bend, r)
                return q is not None and all(abs(q[j] - path[0][j]) <= most[j] + 1e-9 for j in range(3))

            cap = min(abs(v), room / dt) if dt > 0 else abs(v)
            if not fits(cap):  # the degrees really turned in the tick, not the rate at its start
                c_lo, c_hi = 0.0, cap
                for _ in range(10):
                    m = (c_lo + c_hi) / 2
                    c_lo, c_hi = (m, c_hi) if fits(m) else (c_lo, m)
                cap = c_lo
            out[i] = u * cap
        return tuple(out)

    def _pad_unbend(self, a, steps, phi, lo):
        """J3 (almost) straight: the stretched-out arm is a dead point where moving the tip even
        1 mm needs J3 to bend ~10-15 deg at once, which small local steps never find. Search the
        whole range once (same bend side, at least MIN_BEND), keep the line and the tool angle,
        and let the board glide there at its own speed limits."""
        r = list(self.ranges())
        lo2, hi2 = r[1]
        r[1] = (max(lo2, MIN_BEND), hi2) if a["q"][1] >= 0 else (lo2, min(hi2, -MIN_BEND))
        if r[1][0] > r[1][1]:
            return False
        for gx, gz in steps:
            q, miss = k.solve_ik_phi((gx, gz), phi, a["q"], r, lo, 0)
            if miss <= PAD_LINE_TOL and abs(k.tool_dir(q) - phi) <= 0.2:
                a["held"] = False
                a["q"], a["x"], a["z"], a["phi"] = q, gx, gz, phi
                a["sent"] = q
                a.pop("whist", None)
                self.set_arm(q, True, PAD_SEND)  # no speed: the board chases it at its own pace
                self.ik("Tay cầm: gập J3 ra khỏi thế duỗi thẳng…")
                return True
        return False

    def _realign(self):
        """Back to parallel mode: turn the tool back to the chosen direction with the tip at the
        same spot (or the nearest spot where that works), in one smooth joint move."""
        phi = self.wanted_phi()
        if phi is None or not self.arm_ready() or not self.connected:
            return
        q0 = self.pose()
        if abs(k.tool_dir(q0) - phi) < 0.3:
            return
        tip = k.chain(*q0)[3]
        lo, hi = self.z_band()
        goal = (tip[0], min(hi, max(lo, tip[1])))
        q, miss = k.solve_ik_phi(goal, phi, q0, self.ranges(), lo, 0)
        self.set_arm(q, False)
        p = k.chain(*q)[3]
        self.ik("Tay cầm: đầu hút về song song mặt đất" +
                (f", dời tới ({p[0]:.0f}, {p[1]:.0f}) mm vì chỗ cũ không giữ song song được" if miss > 2 else " tại chỗ"))

    def _pad_hold(self):
        """At a limit with the stick still pushed: tell the board once to stop right here
        (speed 0), so it does not run on with the last speed and then pull back."""
        a = self.pad_arm
        if a is None:
            return
        a["V"] = (0.0, 0.0)
        a["qd"] = None
        if a.get("held"):
            return
        a["held"] = True
        self._pad_send_final(a["q"])
        a["sent"] = a["q"]  # the wrist is there now too: the next push starts its delay afresh
        a.pop("whist", None)

    def _pad_send_final(self, q):
        """Stop at pose q (speed 0). The angles on screen follow too: they still hold the delayed
        wrist (_pad_wrist_delay), and the next push would start from that wrong pose, see a tool that
        leans and swing the wrist to "straighten" it (a jerk at every start)."""
        self.arm_pending = {n: round(v, 2) for n, v in zip(k.ARM, self.cal.servos(q))}
        for n, d in self.arm_pending.items():
            self.show_preview(self.joints[n], d, redraw=False)
        self.arm_vel = dict.fromkeys(k.ARM, 0.0)
        self.arm_stream = True
        self.flush_arm()
        self.draw()

    def _servo_vel(self, q0, q1, dt):
        """Servo speeds (deg/s) for a move from tilts q0 to q1 in dt seconds."""
        if dt <= 0:
            return None
        s0, s1 = self.cal.servos(q0), self.cal.servos(q1)
        return {n: (s1[i] - s0[i]) / dt for i, n in enumerate(k.ARM)}

    def _pad_finish_arm(self):
        """Stick released: one last target with speed 0, so the board stops right there (no
        coasting past it and coming back)."""
        for n in k.ARM:
            self.joints[n].dragging = False
        if self.pad_arm is not None and self.connected:
            self._pad_send_final(self.pad_arm["q"])
        self.pad_arm = None

    def _pad_base_step(self, vb, dt):
        """vb: deg/s, never more than the stepper's own speed (BSPEED), so the base keeps up.
        The target sent is PAD_BASE_LEAD seconds ahead: the stepper then never thinks it is
        about to arrive and brakes in the middle of a turn. As the speed eases off, the lead
        shrinks with it, so the base stops on the spot without overshooting."""
        j = self.joints.get("base")
        if j is None or vb == 0:
            if self.pad_base is not None and j is not None:
                # Brake and stay wherever the base got to (BX). Sending it back to the stick's
                # position would turn it back a few degrees, because it runs a little ahead.
                j.dragging = False
                j.pending = None
                self.send("BX")
                self.pad_base = None
            return
        if self.pad_base is None:
            self.pad_base = self.angle_of("base")
        self.pad_base = j.clamp(self.pad_base + vb * dt)
        j.dragging = True
        self.show_preview(j, round(self.pad_base, 1))
        if time.monotonic() - j.last_sent >= PAD_BASE_SEND:
            j.pending = round(j.clamp(self.pad_base + vb * PAD_BASE_LEAD), 1)
            self.flush(j)

    @staticmethod
    def _pad_j5_dir(st):
        """D-pad left/right or LB/RB: -1, 0 or 1. LB + RB together is the Home / safe pose key."""
        h = st.held
        if {"lb", "rb"} <= h:
            return 0
        d = ("right" in h) - ("left" in h) + ("rb" in h) - ("lb" in h)
        return max(-1, min(1, d))

    def _pad_j5_step(self, want, dt):
        """D-pad left/right (or LB/RB) held: J5 turns at `want` deg/s (servo degrees), streamed like the wrist in RT mode.
        Its speed goes up and down in a straight line, always slower than the board can follow: so
        the board never runs past the last angle and turns back (27/12: 12 deg too far, then back).
        Own send timer, so it also moves while the arm streams."""
        j = self.joints.get("gripper")
        now = time.monotonic()
        if j is None or (want == 0 and self.pad_j5 is None):
            return
        if self.pad_j5 is None:
            self.pad_j5 = j.clamp(self.angle_of("gripper"))
            self.pad_j5_v = self.pad_j5_sent = 0.0
            self.pad_j5_goal = None
        lo, hi = j.lo, j.hi
        if not self.carrying:
            self.pad_j5_goal = None
        else:  # suction on: one beat at a time; a beat begun is finished, also after letting go
            if self.pad_j5_goal is None and want != 0:
                if self.pad_j5_v != 0:
                    want = 0.0  # suction came on in mid-turn: stop first
                elif now >= self.pad_j5_beat:
                    size = J5_BEAT_FINE if abs(want) <= PAD_SLOW["j5"] else J5_BEAT
                    self.pad_j5_goal = j.clamp(self.pad_j5 + math.copysign(size, want))
                    self.pad_j5_beat = now + J5_BEAT / self.s["pad"].get("j5_carry_speed", J5_BEAT_SPEED)
                else:
                    return  # resting
            if self.pad_j5_goal is not None:
                goal = self.pad_j5_goal
                want = math.copysign(self.s["pad"]["j5_speed"], goal - self.pad_j5)
                lo, hi = min(goal, self.pad_j5), max(goal, self.pad_j5)
        acc = SERVO_LIMITS["gripper"][1] * SYNC_ACC * (CARRY_ARM if self.carrying else 1.0)
        step = acc * dt
        v = self.pad_j5_v + max(-step, min(step, want - self.pad_j5_v))
        room = (hi if v > 0 else lo) - self.pad_j5  # brake in time for the limit (or the end of the beat)
        top = math.sqrt(2 * acc * abs(room)) if room * v > 0 else 0.0
        v = max(-top, min(top, v))
        nxt = j.clamp(self.pad_j5 + v * dt)
        if abs(room) < 0.05 and v * want >= 0:
            v = 0.0
            if self.pad_j5_goal is not None:
                nxt = self.pad_j5_goal
        before, self.pad_j5, self.pad_j5_v = self.pad_j5, nxt, v
        d = round(nxt, 2)
        self.show_preview(j, d)
        if v == 0:  # stopped: let go, or at a limit
            if j.dragging or want == 0:
                self.send(f"JS * * * {d:.2f}:0")
                j.deg = d
            j.dragging = False
            if want == 0 or self.pad_j5_goal is not None:
                self.pad_j5 = self.pad_j5_goal = None
            return
        j.dragging = True
        if now - self.pad_j5_sent >= PAD_SEND:
            # Where this step starts, with its speed: the board makes the same step. The angle after
            # it would put the board one step ahead, to be taken back at the stop.
            self.send(f"JS * * * {before:.2f}:{v:.1f}")
            j.deg = d
            self.pad_j5_sent = now

    # ---------- shutdown ----------

    def closeEvent(self, e):
        cfg.save_app(self.s)
        if self.link is not None:
            if self.master.on:
                self.master.exit()
            if self.pad_arm or self.pad_base or self.pad_j5 is not None:
                self.send("X")
            self.link.close()
        super().closeEvent(e)


def main(argv=None):
    import argparse

    ap = argparse.ArgumentParser(description="Robot arm control")
    ap.add_argument("--port", help="serial port, e.g. COM4 (default: find the ESP32-C3)")
    ap.add_argument("--open", choices=["calib", "j5"], help="open this part of the page at start")
    ap.add_argument("--screenshot", help="render the window to this PNG and exit (no board)")
    args = ap.parse_args(argv)
    app = QApplication(sys.argv[:1])
    app.setApplicationName("Robot Arm")
    app.setStyle("Fusion")
    app.setPalette(theme.palette())
    win = MainWindow(args.port, use_link=not args.screenshot)
    if args.screenshot:
        demo(win)
        win.resize(1440, 1400)
        win.show()
        QApplication.processEvents()
        win.grab().save(args.screenshot)
        return 0
    win.showMaximized()
    if args.open:
        win.show_section(args.open)
    return app.exec()


def demo(win: MainWindow):
    """Feed the window the board's usual replies, for screenshots and tests without a board."""
    win.set_connected("COM4")
    for ln in ["B <deg>    base -175 to 175", "  S0 <deg>   shoulder 45.6 to 180.0",
               "  S1 <deg>   elbow 7.0 to 170.0", "  S2 <deg>   wrist 0.0 to 90.0",
               "  S3 <deg>   gripper 0.0 to 180.0",
               "base      20.0 (open loop)",
               "S0 shoulder 100.0  (GPIO0, 45.6 to 180.0)", "S1 elbow    130.0  (GPIO1, 7.0 to 170.0)",
               "S2 wrist    30.0  (GPIO3, 0.0 to 90.0)", "S3 gripper  90.0  (GPIO10, 0.0 to 180.0)",
               "suction   off", "base speed 60 deg/s", "base scale 1.000 (22.22 steps/deg)"]:
        win.on_line(ln)
