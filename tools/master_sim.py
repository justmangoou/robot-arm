"""Master arm simulation: the small master arm drawn live from its pots, next to the big arm pose
it would command (1:1 joint angles). Nothing is sent that moves the arm: only P and MIMIC 1/0.

Run:  python tools/master_sim.py [COM4] [--home-now]
Close the arm app and the monitor first (one program per serial port).

Home: put the master in its start pose and press "Đặt home = tư thế hiện tại". The master's pots
at that moment are paired with the big arm's current angles (from the board, P). From then on
each joint = its home angle + the pot's turn since home (WH148: ~88 counts per degree), times
the joint's sign ("Đảo" if the drawing turns the wrong way). Saved in settings.json, key "master".
"""
import math
import re
import sys
import time
from pathlib import Path

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QCheckBox, QDoubleSpinBox, QGridLayout, QFrame, QHBoxLayout, QLabel,
                               QMessageBox, QPushButton, QVBoxLayout, QWidget)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from armapp import kinematics as k  # noqa: E402
from armapp import settings as cfg  # noqa: E402
from armapp.master_board import find_port, use_port  # noqa: E402
from armapp.master_link import Link, switch_to, to_arm_app  # noqa: E402
from armapp.main_window import MASTER  # noqa: E402

USE_J5 = MASTER.get("j5", True)  # False: the master's J5 pot is not used (too noisy)
USE_J1 = MASTER.get("j1", True)  # False: the master's base pot is not used (too noisy)
UNUSED = {i for i, on in ((0, USE_J1), (4, USE_J5)) if not on}
from armapp.pin_finder import PinFinder  # noqa: E402
from armapp.trace import Trace  # noqa: E402
from armapp.joint_watch import COLORS, FAULT, JointWatch  # noqa: E402
from armapp.master_filter import (COUNTS_PER_DEG, DrivePots, ADS_INPUTS, apply_map, channel_map,  # noqa: E402
                                  explain_bus, master_deg, BaseRatio, SWITCH_FLIP, switch_counts)

# Master arm lengths, mm (half of the big arm, docs/context: L1 57.5, L2 60, tip 58)
M_L1, M_L2, M_L4 = 57.5, 60.0, 58.0
# Home pose = every arm joint against its hard stop (HANDOFF 15/12: master stops J2 -120/+68,
# J3 +-107, J4 -27, CAD sign). In tilts (+ = leaning forward): shoulder leans back 68, elbow folds
# forward 107, wrist 27 -> the "Z" pose in Vinh's photo (22/12). Easy to find again by hand.
STOP_HOME_TILTS = (-68.0, 107.0, 27.0)
HOME_CHECK_DEG = 15.0  # a new home this far from the saved one (J2..J4): ask first
JOINTS = ["J1 đế", "J2 vai", "J3 khuỷu", "J4 cổ tay", "J5 xoay"]
SERVO = ["base", "shoulder", "elbow", "wrist", "gripper"]
RE_SERVO = re.compile(r"^S(\d) +(\S+) +(-?[\d.]+)( off)?\s+\(GPIO\d+, (-?[\d.]+) to (-?[\d.]+)\)")
RE_BASE = re.compile(r"^base\s+(-?[\d.]+)")
VOLT = 4.096 / 32768


def ok_data(sim):
    return time.monotonic() - sim.last_ok < 0.3 and all(c is not None for c in sim.counts)


def chain_len(q, h, l1, l2, l4):
    """Side-view points [base top, J2, J3, J4, tip] for tilts q (same maths as kinematics.chain)."""
    pts = [(0.0, 0.0), (0.0, h)]
    ang, x, z = 0.0, 0.0, h
    for length, d in ((l1, q[0]), (l2, q[1]), (l4, q[2] + k.TOOL_OFFSET)):
        ang += d
        x += length * math.sin(math.radians(ang))
        z += length * math.cos(math.radians(ang))
        pts.append((x, z))
    return pts


class SideView(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 280)
        self.big = None     # big arm tilts (a1, a2, a3), now
        self.master = None  # master tilts, drawn x2 over the big arm
        self.home = None    # master home tilts, drawn dashed so the hand can match it
        self.colors = {}    # "J2".."J4" -> colour of that joint's state

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#14171c"))
        w, h = self.width(), self.height()
        s = min(w / 560, h / 420)
        ox, oy = w * 0.45, h * 0.88
        pt = lambda x, z: QPointF(ox + x * s, oy - z * s)
        p.setPen(QPen(QColor("#30363d"), 1))
        p.drawLine(pt(-280, 0), pt(280, 0))
        p.setPen(QColor("#8b949e"))
        p.drawText(10, 20, "Nhìn ngang. Xám = tay lớn sẽ tới (góc khớp 1:1). Xanh = tay master (vẽ ×2). "
                           "Nét đứt = tư thế home.")

        def arm(q, lengths, color, width, style=Qt.SolidLine):
            pts = [pt(*xy) for xy in chain_len(q, *lengths)]
            p.setPen(QPen(QColor(color), width, style, Qt.RoundCap, Qt.RoundJoin))
            for a, b in zip(pts, pts[1:]):
                p.drawLine(a, b)
            p.setBrush(QColor(color))
            for c in pts[1:4]:
                p.drawEllipse(c, width * 0.7, width * 0.7)
            p.drawEllipse(pts[-1], width * 0.9, width * 0.9)

        if self.big is not None:
            arm(self.big, (k.H, k.L1, k.L2, k.L4), "#6e7681", 14)
        if self.home is not None:
            arm(self.home, (k.H, 2 * M_L1, 2 * M_L2, 2 * M_L4), "#d29922", 3, Qt.DashLine)
        if self.master is not None:
            arm(self.master, (k.H, 2 * M_L1, 2 * M_L2, 2 * M_L4), "#5fa8ff", 5)
            f = QFont()
            f.setPointSize(13)
            f.setBold(True)
            p.setFont(f)
            pts = [pt(*xy) for xy in chain_len(self.master, k.H, 2 * M_L1, 2 * M_L2, 2 * M_L4)]
            for name, c in zip(("J2", "J3", "J4"), pts[1:4]):
                p.setPen(QColor(self.colors.get(name, "#e6e6e6")))
                p.drawText(QPointF(c.x() + 10, c.y() - 10), name)


class PosBar(QWidget):
    """0 V ... 3.3 V with the reading as a marker; red ends = end of the pot."""

    def __init__(self):
        super().__init__()
        self.v = None
        self.color = "#58a6ff"
        self.setMinimumSize(160, 16)

    def paintEvent(self, _):
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#222831"))
        p.fillRect(0, 0, int(0.03 * w), h, QColor("#5a1d1d"))
        p.fillRect(int(0.97 * w), 0, w, h, QColor("#5a1d1d"))
        if self.v is not None:
            x = int(max(0.0, min(1.0, self.v / 26400)) * w)
            p.fillRect(x - 3, 0, 6, h, QColor(self.color))


class JointPanel(QWidget):
    """One row per joint: name, ADS input, position, state badge, why."""

    NAMES = ["J1  ĐẾ", "J2  VAI", "J3  KHUỶU", "J4  CỔ TAY", "J5  ĐẦU XOAY", "CÔNG TẮC"]

    def __init__(self):
        super().__init__()
        g = QGridLayout(self)
        g.setContentsMargins(0, 4, 0, 0)
        g.setVerticalSpacing(3)
        big = QFont()
        big.setPointSize(13)
        big.setBold(True)
        small = QFont()
        small.setPointSize(9)
        self.rows = []
        for i, n in enumerate(self.NAMES):
            name = QLabel(n)
            name.setFont(big)
            name.setMinimumWidth(150)
            ads = QLabel("")
            ads.setStyleSheet("color:#8b949e")
            ads.setFont(small)
            bar = PosBar()
            badge = QLabel("–")
            badge.setFont(big)
            badge.setMinimumWidth(130)
            badge.setAlignment(Qt.AlignCenter)
            why = QLabel("")
            why.setWordWrap(True)
            why.setMinimumWidth(320)
            for c, wdg in enumerate((name, ads, bar, badge, why)):
                g.addWidget(wdg, i, c)
            self.rows.append((name, ads, bar, badge, why))
        g.setColumnStretch(2, 1)
        g.setColumnStretch(4, 2)

    def hide_row(self, i, hidden):
        for wdg in self.rows[i]:
            wdg.setVisible(not hidden)

    def show_row(self, i, ads, value, state, why):
        name, ads_l, bar, badge, why_l = self.rows[i]
        color = COLORS.get(state, COLORS[None])
        ads_l.setText(ads)
        bar.v, bar.color = value, color
        bar.update()
        badge.setText(state or "–")
        badge.setStyleSheet(f"color:#0d1117;background:{color};border-radius:4px;padding:2px 6px")
        name.setStyleSheet(f"color:{color}")
        why_l.setText(why)


class Dial(QWidget):
    """Top view: an angle as a needle (base turn)."""

    def __init__(self, title):
        super().__init__()
        self.title = title
        self.setMinimumSize(140, 140)
        self.big = self.master = None
        self.color = "#8b949e"

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#14171c"))
        w, h = self.width(), self.height()
        c = QPointF(w / 2, h / 2 + 8)
        r = min(w, h) / 2 - 22
        p.setPen(QPen(QColor("#30363d"), 2))
        p.drawEllipse(c, r, r)
        f = QFont()
        f.setPointSize(12)
        f.setBold(True)
        p.setFont(f)
        p.setPen(QColor(self.color))
        p.drawText(8, 18, self.title)
        for ang, color, width in ((self.big, "#6e7681", 10), (self.master, "#5fa8ff", 4)):
            if ang is None:
                continue
            a = math.radians(ang)
            p.setPen(QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(c, QPointF(c.x() + r * math.sin(a), c.y() - r * math.cos(a)))


class Sim(QWidget):
    def __init__(self, port, home_now=False, link=None):
        """link: an armapp.master_link.SharedLink when shown inside the arm app (shares its port)."""
        super().__init__()
        self.home_now = home_now  # --home-now: take home 2 s after the first data
        self.t_start = time.monotonic()
        self.setWindowTitle(f"Mô phỏng tay master — {port}")
        self.setStyleSheet("QWidget{background:#14171c;color:#e6e6e6} QPushButton{padding:6px 14px}")
        self.port = port
        self.embedded = link is not None
        self.link = link if link is not None else Link(port)
        self.buf = b""
        self.filt = DrivePots()  # same filter as master mode: the green line is what the arm follows
        self.ratio = BaseRatio()
        self.counts = [None] * 5   # filtered
        self.sw = None
        self.last_ok = 0.0
        self.last_ask = 0.0
        self.err = ""
        self.err_t = 0.0
        self.board = {}            # servo name -> (angle, lo, hi); "base" -> angle
        self.s = cfg.load()
        self.cal = k.Calib(self.s["upright"], self.s["trim"], self.s["flip"], self.s.get("wrist_cal") or [],
                           self.s.get("scale") or {})
        k.L4 = float(self.s.get("tool_len", k.L4))
        m = self.s.get("master") or {}
        self.unused = set(UNUSED)  # joints shown as not used; the arm app changes it with its J1 box
        self.home_counts = m.get("home_counts")
        self.home_deg = m.get("home_deg")      # [base deg, a1, a2, a3 tilts, J5 servo deg]
        self.sign = m.get("sign") or [1, 1, 1, 1, 1]
        self.cmap = channel_map(self.s)  # which ADS input is which joint (tools/master_pins.py)

        big = QFont()
        big.setPointSize(12)
        self.status = QLabel("Đang chờ dữ liệu…")
        self.status.setFont(big)
        self.status.setWordWrap(True)
        self.side = SideView()
        self.watch = [JointWatch() for _ in range(5)]
        self.panel = JointPanel()
        self.dial_b = Dial("J1 ĐẾ (nhìn từ trên)")
        grid = QGridLayout()
        heads = ["Khớp", "Góc home", "Chiết áp", "Đã xoay từ home", "Góc master", "Lệnh cho tay lớn", "Đảo"]
        for c, t in enumerate(heads):
            lab = QLabel(t)
            lab.setStyleSheet("color:#8b949e")
            grid.addWidget(lab, 0, c)
        mono = QFont("Consolas")
        mono.setPointSize(11)
        self.rows = []
        self.home_spin = []
        for i, n in enumerate(JOINTS):
            labs = [QLabel(n)] + [QLabel("–") for _ in range(4)]
            for lab in labs[1:]:
                lab.setFont(mono)
            # Home angle of this joint (the master's start pose): typed in, matched to the real arm by eye
            spin = QDoubleSpinBox()
            spin.setRange(-180.0, 180.0)
            spin.setDecimals(1)
            spin.setSingleStep(1.0)
            spin.setSuffix("°")
            spin.setFocusPolicy(Qt.StrongFocus)  # no change by scrolling past it
            spin.setValue(self.home_deg[i] if self.home_deg else 0.0)
            spin.valueChanged.connect(lambda v, i=i: self.set_home_deg(i, v))
            self.home_spin.append(spin)
            flip = QCheckBox()
            flip.setChecked(self.sign[i] < 0)
            flip.toggled.connect(lambda on, i=i: self.set_sign(i, on))
            for c, wdg in enumerate([labs[0], spin] + labs[1:] + [flip]):
                grid.addWidget(wdg, i + 1, c)
            self.rows.append(labs)
        home = QPushButton("Ghi chiết áp: tay master đang ở tư thế home")
        home.clicked.connect(self.set_home)
        copy = QPushButton("Góc home = góc tay lớn hiện tại")
        copy.clicked.connect(self.copy_big)
        stops = QPushButton("Góc home = tư thế chạm chặn (vai ngả sau hết, khuỷu gập hết, cổ tay chạm chặn)")
        stops.setToolTip("Vai −68°, khuỷu +107°, cổ tay +27° (góc nghiêng). Đặt tay master vào đúng tư thế này "
                         "rồi bấm \"Ghi chiết áp\".")
        stops.clicked.connect(self.home_at_stops)
        ask = QPushButton("Đọc lại tay lớn (P)")
        ask.clicked.connect(lambda: self.link.write(b"P\n"))
        restart = QPushButton("Khởi động lại kết nối (đọc lại từ đầu)")
        restart.setToolTip("Mở lại cổng, gỡ + quét lại bus I2C, xóa bộ lọc, đọc lại tay lớn")
        restart.clicked.connect(self.restart)
        pins = QPushButton("Đọc lại khớp (nhận diện chân)")
        pins.setToolTip("Xoay lần lượt từng khớp: tìm khớp nào cắm vào đầu vào nào của ADS")
        pins.clicked.connect(self.open_finder)
        tools_row = QHBoxLayout()
        tools_row.addWidget(restart)
        tools_row.addWidget(pins)
        pot_test = QPushButton("Test từng chiết áp (khi hàn lại)")
        pot_test.setToolTip("Mở công cụ test lần lượt J1 … J5 rồi công tắc: để yên / xoay hết tầm / để yên, báo ĐẠT hay HỎNG")
        pot_test.clicked.connect(lambda: switch_to("master_pottest.py", self.port, self))
        if not self.embedded:  # it opens another program on the port: only from the stand-alone sim
            tools_row.addWidget(pot_test)
            to_app = QPushButton("Về điều khiển Xbox")
            to_app.setToolTip("Đóng cửa sổ này, mở app tay máy (tay cầm Xbox) trên cùng cổng")
            to_app.clicked.connect(lambda: to_arm_app(self.port, self))
            tools_row.addWidget(to_app)
        # live graphs of J1..J4; the angle table is for setting up home, folded away
        self.traces = [Trace(220, 110) for _ in range(4)]
        self.trace_l = [QLabel(JointPanel.NAMES[i]) for i in range(4)]
        self.trace_t = 0.0
        tgrid = QGridLayout()
        tgrid.setHorizontalSpacing(10)
        for i, (tr, lab) in enumerate(zip(self.traces, self.trace_l)):
            tr.setMaximumHeight(150)
            tr.setToolTip("Xám = số thô, xanh = sau lọc (tay lớn bám đường này). 10 giây gần nhất.")
            tgrid.addWidget(lab, i // 2 * 2, i % 2)
            tgrid.addWidget(tr, i // 2 * 2 + 1, i % 2)
            tgrid.setColumnStretch(i % 2, 1)
        self.setup_btn = QPushButton()
        self.setup_btn.setCheckable(True)
        self.setup_btn.toggled.connect(self.show_setup)
        self.locked = [home, self.setup_btn, pins, restart]  # not while the arm follows
        self.home_l = QLabel()
        self.home_l.setStyleSheet("color:#8b949e")
        self.home_l.setWordWrap(True)

        # joint finder panel (hidden until "Đọc lại khớp"): replaces the table while it runs
        self.finder = PinFinder()
        self.finder_box = QFrame()
        self.finder_box.setStyleSheet("QFrame{border:1px solid #30363d;border-radius:6px}"
                                      "QLabel{border:none}")
        fb = QVBoxLayout(self.finder_box)
        self.f_task = QLabel()
        self.f_task.setFont(big)
        self.f_task.setWordWrap(True)
        self.f_task.setStyleSheet("color:#f0b429")
        fb.addWidget(self.f_task)
        fgrid = QGridLayout()
        for c, t in enumerate(["Đầu vào", "Số đo", "Điện áp", "Xoay bước này", "Là khớp"]):
            lab = QLabel(t)
            lab.setStyleSheet("color:#8b949e")
            fgrid.addWidget(lab, 0, c)
        self.f_rows = []
        for i, n in enumerate(ADS_INPUTS):
            labs = [QLabel(n)] + [QLabel("–") for _ in range(4)]
            for lab in labs[1:]:
                lab.setFont(mono)
            for c, lab in enumerate(labs):
                fgrid.addWidget(lab, i + 1, c)
            self.f_rows.append(labs)
        fb.addLayout(fgrid)
        self.f_sum = QLabel()
        self.f_sum.setFont(mono)
        self.f_sum.setWordWrap(True)
        fb.addWidget(self.f_sum)
        fbtn = QHBoxLayout()
        for text, fn in (("Bắt đầu lại", lambda: self.finder.start(time.monotonic())),
                         ("Làm lại bước", lambda: self.finder.redo(time.monotonic())),
                         ("Bỏ qua bước", lambda: self.finder.skip(time.monotonic())),
                         ("Đóng (không lưu)", self.close_finder)):
            b = QPushButton(text)
            b.clicked.connect(fn)
            fbtn.addWidget(b)
        self.f_save = QPushButton("Lưu bảng chân")
        self.f_save.setStyleSheet("QPushButton{background:#238636}")
        self.f_save.clicked.connect(self.save_finder)
        fbtn.addWidget(self.f_save)
        fb.addLayout(fbtn)
        self.finder_box.hide()

        # left: drawings; right: numbers and buttons (fits a 1366x768 laptop screen)
        dials = QHBoxLayout()
        dials.addWidget(self.dial_b)
        left = QVBoxLayout()
        left.addWidget(self.side, 3)
        left.addLayout(dials, 2)
        right = QVBoxLayout()
        right.addWidget(self.status)
        right.addLayout(tools_row)
        right.addWidget(self.panel)
        right.addWidget(self.finder_box)
        self.normal_box = QWidget()
        nb = QVBoxLayout(self.normal_box)
        nb.setContentsMargins(0, 0, 0, 0)
        nb.addLayout(tgrid)
        nb.addWidget(home)
        nb.addWidget(self.setup_btn)
        self.setup_box = QWidget()
        sb = QVBoxLayout(self.setup_box)
        sb.setContentsMargins(0, 0, 0, 0)
        sb.addLayout(grid)
        sb.addWidget(ask)
        sb.addWidget(stops)
        sb.addWidget(copy)
        nb.addWidget(self.setup_box)
        nb.addWidget(self.home_l)
        right.addWidget(self.normal_box)
        right.addStretch()
        lay = QHBoxLayout(self)
        lay.addLayout(left, 2)
        lay.addLayout(right, 3)
        if not self.embedded:
            avail = QApplication.primaryScreen().availableGeometry()
            self.resize(min(1300, avail.width() - 40), min(700, avail.height() - 40))
            self.move(avail.x() + 20, avail.y() + 10)
        if 4 in self.unused:  # J5 is not driven by the master: nothing to show
            self.panel.hide_row(4, True)
            for c in range(grid.columnCount()):
                grid.itemAtPosition(5, c).widget().hide()
        self.show_setup(False)
        self.show_home()

        self.link.write(b"P\n")
        self.timer = QTimer(self, interval=30, timeout=self.poll)
        self.timer.start()

    # ---------- graph ----------

    def show_setup(self, on):
        self.setup_box.setVisible(on)
        self.home_l.setVisible(on or self.home_counts is None)
        self.setup_btn.setText("Ẩn bảng góc home ▴" if on else "Chỉnh góc home, đảo chiều ▾")

    def lock(self, on):
        """The arm is following: no change of home, direction or wiring under it."""
        if on and self.setup_btn.isChecked():
            self.setup_btn.setChecked(False)
        for wdg in self.locked:
            wdg.setEnabled(not on)

    def add_trace(self, now, vals):
        for i, tr in enumerate(self.traces):
            if vals[i] >= 0:
                tr.add(now, vals[i], self.counts[i])

    def render_traces(self, now, turned, cmd):
        if now - self.trace_t < 0.1:  # the arm's control loop shares this thread: draw no more than needed
            return
        self.trace_t = now
        for i, (tr, lab) in enumerate(zip(self.traces, self.trace_l)):
            text = JointPanel.NAMES[i]
            if turned is not None and i not in self.unused:
                lo, hi = self.board.get(SERVO[i], (0, -1e9, 1e9))[1:]
                text += f"   {turned[i]:+.1f}° → tay lớn {cmd[i]:.1f}°"
                if not lo <= cmd[i] <= hi:
                    text += f"  (tay lớn chỉ tới {min(max(cmd[i], lo), hi):.0f}°)"
            lab.setText(text)
            tr.update()

    # ---------- home / sign ----------

    def big_now(self):
        """Big arm as the board last reported it: [base, a1, a2, a3, J5 servo], or None."""
        if not all(n in self.board for n in SERVO):
            return None
        q = self.cal.tilts([self.board[n][0] for n in k.ARM])
        return [self.board["base"][0], *q, self.board["gripper"][0]]

    def set_home(self):
        """The master is in its home pose now: remember its pots. Home angles stay as typed."""
        if any(c is None for c in self.counts):
            self.home_l.setText("Chưa ghi được: chưa có số đo tay master.")
            self.home_l.show()
            return
        if self.home_counts is not None and not self.home_now_ok():
            return
        self.home_counts = [round(c, 1) for c in self.counts]
        if self.home_deg is None:
            self.home_deg = [s.value() for s in self.home_spin]
        self.save()
        self.show_home()
        if not self.setup_btn.isChecked():
            self.home_l.setText(f"Đã ghi chiết áp ở tư thế home lúc {time.strftime('%H:%M:%S')}.")
        self.home_l.show()

    def home_now_ok(self) -> bool:
        """Home is always the same pose (arm folded on its stops), so J2..J4 should read about the same as
        last time. The base has no stop: not checked. Ask before saving something else."""
        far = [f"{JOINTS[i]} {(self.counts[i] - self.home_counts[i]) / COUNTS_PER_DEG:+.0f}°" for i in (1, 2, 3)
               if abs(self.counts[i] - self.home_counts[i]) > HOME_CHECK_DEG * COUNTS_PER_DEG]
        if not far:
            return True
        q = QMessageBox.question(
            self, "Ghi home",
            "Tư thế này khác home đã lưu: " + ", ".join(far) + ".\n\nHome phải là tư thế gập hết: vai ngả sau hết, "
            "khuỷu gập hết, cổ tay chạm chặn. Ghi sai thì tay lớn sẽ lệch đúng chừng đó.\n\n"
            "Tay master đang ĐÚNG tư thế gập hết và vẫn muốn ghi?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        return q == QMessageBox.Yes

    def copy_big(self):
        big = self.big_now()
        if big is None:
            self.home_l.setText("Chưa có góc tay lớn: bấm \"Đọc lại tay lớn\".")
            return
        for spin, v in zip(self.home_spin, big):
            spin.setValue(round(v, 1))

    def home_at_stops(self):
        for i, v in enumerate(STOP_HOME_TILTS, start=1):
            self.home_spin[i].setValue(v)

    def set_home_deg(self, i, v):
        if self.home_deg is None:
            self.home_deg = [s.value() for s in self.home_spin]
        self.home_deg[i] = v
        self.save()
        self.show_home()

    def set_sign(self, i, on):
        self.sign[i] = -1 if on else 1
        self.save()

    def save(self):
        s = cfg.load()  # fresh copy: only the "master" key changes
        m = s.get("master") or {}
        m.update({"home_counts": self.home_counts, "home_deg": self.home_deg, "sign": self.sign})
        s["master"] = m
        cfg.save(s)

    def show_home(self):
        if self.home_counts is None:
            self.home_l.setText("Chưa có home. Gõ góc home từng khớp (cột \"Góc home\"), đặt tay master đúng tư thế đó, "
                                "rồi bấm \"Ghi chiết áp\".")
        else:
            d = self.home_deg
            self.home_l.setText(f"Home: chiết áp {self.home_counts}  ↔  đế {d[0]:.1f}°, "
                                f"vai/khuỷu/cổ tay (góc nghiêng, 0 = thẳng đứng, + = ngả ra trước) "
                                f"{d[1]:.1f}° / {d[2]:.1f}° / {d[3]:.1f}°, J5 servo {d[4]:.1f}°. "
                                "Hình xanh chưa giống tay thật lúc ở home: sửa cột \"Góc home\". "
                                "Khớp nào quay ngược chiều tay thật: tích \"Đảo\".")

    # ---------- joint finder ----------

    def open_finder(self):
        self.normal_box.hide()
        self.finder_box.show()
        self.finder.start(time.monotonic())

    def close_finder(self):
        self.finder.step = -1
        self.finder_box.hide()
        self.normal_box.show()

    def save_finder(self):
        m = self.finder.final_map()
        changed = m != self.cmap
        s = cfg.load()
        master = s.get("master") or {}
        master["channel_map"] = m
        s["master"] = master
        cfg.save(s)
        self.cmap = m
        if changed:  # old home readings came from other inputs: take home again
            self.home_counts = None
            self.save()
        self.filt.reset()
        self.counts = [None] * 5
        self.close_finder()
        self.show_home()
        self.home_l.show()
        self.home_l.setText(("Đã lưu bảng chân mới. " if changed else "Bảng chân không đổi. ")
                            + "Giờ đặt tay master về tư thế home (gập như ảnh) rồi bấm \"Ghi chiết áp\". "
                            + "Khớp nào quay ngược chiều tay thật: tích \"Đảo\".")

    def render_finder(self, now):
        f = self.finder
        f.tick(now)
        self.f_task.setText(f.msg)
        role_of = {v: r for r, v in f.found.items()}
        for i, labs in enumerate(self.f_rows):
            v = f.now_v[i]
            labs[1].setText("–" if v is None else f"{v:6d}")
            labs[2].setText("–" if v is None else f"{v * VOLT:4.2f} V")
            sp = f.span(i)
            labs[3].setText(f"{sp / COUNTS_PER_DEG:4.0f}°" if f.lo[i] is not None else "–")
            labs[3].setStyleSheet("color:#f0b429" if sp > 1500 and f.t_done is None else "")
            labs[4].setText(role_of.get(i, ""))
        self.f_sum.setText(f.summary(self.cmap))
        self.f_save.setEnabled(f.finished() or bool(f.found))

    # ---------- serial ----------

    def restart(self):
        """Start reading again: reopen the port, recover + re-scan I2C, reset the filter, ask the big arm."""
        self.buf = b""
        self.err = ""
        self.last_ok = 0.0
        self.last_ask = time.monotonic()  # restart() already turns the stream on
        self.filt.reset()
        self.counts = [None] * 5
        self.sw = None
        self.board = {}
        if self.link.restart():
            self.link.write(b"P\n")

    def poll(self):
        self.buf += self.link.read()
        now = time.monotonic()
        if self.link.ser is not None and now - self.last_ok > 1.0 and now - self.last_ask > 1.0:
            self.link.write(b"MIMIC 1\n")
            self.last_ask = now
            if not self.board:
                self.link.write(b"P\n")  # port came back: the big arm's angles too
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").strip()
            if self.link.note_line(ln):
                continue
            if explain_bus(ln):
                self.err = explain_bus(ln)
                self.err_t = now
                continue
            if ln.startswith("A ") and not ln.startswith("A ERR"):
                try:
                    vals = [int(v) for v in ln.split()[1:8]]
                except ValueError:
                    continue
                if len(vals) < 7:
                    continue
                if self.finder_box.isVisible():
                    self.finder.feed(vals, now)  # raw, firmware order
                vals = self.ratio.apply(apply_map(vals, self.cmap), now)  # base: ratiometric
                self.last_ok = now
                self.counts = self.filt.feed(vals[:5], now)
                self.sw = switch_counts(vals[5])
                self.add_trace(now, vals)
                for wch, v in zip(self.watch, vals[:5]):
                    wch.feed(v, now)
                continue
            m = RE_SERVO.match(ln)
            if m:
                self.board[m.group(2)] = (float(m.group(3)), float(m.group(5)), float(m.group(6)))
                continue
            m = RE_BASE.match(ln)
            if m:
                self.board["base"] = (float(m.group(1)), -175.0, 175.0)
        if self.home_now and now - self.t_start > 2.5 and ok_data(self) and self.big_now() is not None:
            self.home_now = False
            self.set_home()
        self.render(now)
        if self.finder_box.isVisible():
            self.render_finder(now)

    # ---------- joint panel ----------

    def render_panel(self, now, alive):
        colors = {}
        for i, wch in enumerate(self.watch):
            wch.update(now, alive)
            if i in self.unused:
                self.panel.show_row(i, ADS_INPUTS[self.cmap[i]], None, None, "KHÔNG DÙNG (tạm bỏ: nhiễu)")
                colors[f"J{i + 1}"] = COLORS[None]
                continue
            self.panel.show_row(i, ADS_INPUTS[self.cmap[i]], wch.value, wch.state,
                                wch.why + (" · vẫn bám theo" if self.filt.noisy[i] else ""))
            colors[f"J{i + 1}"] = COLORS.get(wch.state, COLORS[None])
        self.side.colors = colors
        self.dial_b.color = colors["J1"]
        sw = self.sw if alive else None
        if sw is None or sw < 0:
            st, why = "NHẢ", "TẮT (không có tín hiệu)"
        elif sw * VOLT > 2.8:
            st, why = "HÚT", "BẬT, ≈ 0 V (đã đảo chiều)" if SWITCH_FLIP else "BẬT, ≈ 3,3 V"
        elif sw * VOLT < 0.5:
            st, why = "NHẢ", "TẮT, ≈ 3,3 V (đã đảo chiều)" if SWITCH_FLIP else "TẮT (không có tín hiệu, 0 V)"
        else:
            st, why = FAULT, f"{sw * VOLT:.2f} V: công tắc chỉ có 0 V hoặc 3,3 V → dây công tắc sai / đang là chiết áp"
        COLORS.setdefault("HÚT", "#ffa657")
        COLORS.setdefault("NHẢ", "#3fb950")
        self.panel.show_row(5, ADS_INPUTS[self.cmap[5]], sw if sw is not None and sw >= 0 else None, st, why)

    # ---------- drawing ----------

    def render(self, now):
        ok = now - self.last_ok < 0.3
        i2c = f"   (kiểm tra I2C: {self.link.i2c})" if self.link.i2c else ""
        if self.link.status():
            self.status.setText("● " + self.link.status())
        elif ok:
            self.status.setText("● Đang nhận số đo tay master" + i2c)
        else:
            self.status.setText("● Mất tín hiệu tay master: "
                                + (self.err if now - self.err_t < 3 else "bấm \"Khởi động lại kết nối\"") + i2c)
        self.status.setStyleSheet("color:#3fb950" if ok and not self.link.status() else "color:#ff7b72")
        big = self.big_now()
        self.side.big = big[1:4] if big else None
        self.side.home = [s.value() for s in self.home_spin[1:4]]
        self.dial_b.big = big[0] if big else None
        turned = cmd = None
        if self.home_counts is None or any(c is None for c in self.counts):
            for i, labs in enumerate(self.rows):
                c = self.counts[i]
                labs[1].setText("–" if c is None else f"{c:7.0f}")
            self.side.master = None
            self.dial_b.master = None
        else:
            mdeg, turned = master_deg(self.counts, self.home_counts, self.home_deg, self.sign)
            servo_arm = self.cal.servos(mdeg[1:4])
            cmd = [mdeg[0], *servo_arm, mdeg[4]]
            for i, labs in enumerate(self.rows):
                labs[1].setText(f"{self.counts[i]:7.0f}")
                labs[2].setText(f"{turned[i]:+7.1f}°")
                labs[3].setText(f"{mdeg[i]:7.1f}°")
                name = SERVO[i]
                lo, hi = self.board.get(name, (0, -1e9, 1e9))[1:]
                out = not (lo <= cmd[i] <= hi)
                labs[4].setText(f"{name} {cmd[i]:6.1f}°" + ("  NGOÀI GIỚI HẠN" if out else ""))
                labs[4].setStyleSheet("color:#ff7b72" if out else "")
                if i in self.unused:
                    labs[2].setText("–")
                    labs[3].setText("–")
                    labs[4].setText(f"không dùng: tay lớn giữ nguyên {SERVO[i]}")
                    labs[4].setStyleSheet("color:#8b949e")
            self.side.master = mdeg[1:4]
            self.dial_b.master = mdeg[0] if 0 not in self.unused else None
        self.render_panel(now, ok)
        self.side.update()
        self.dial_b.update()
        self.render_traces(now, turned, cmd)

    def closeEvent(self, e):
        self.link.close()
        super().closeEvent(e)


def main():
    app = QApplication(sys.argv)
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = args[0] if args else find_port() or "COM4"
    use_port(port)
    w = Sim(port, home_now="--home-now" in sys.argv)
    w.showMaximized()  # always fits, whatever the screen and Windows scaling
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
