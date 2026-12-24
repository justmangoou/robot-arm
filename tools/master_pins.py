"""Find which ADS1115 input each master-arm wire is plugged into, and save it.

Run:  python tools/master_pins.py [COM4]
Close the arm app, master_sim and master_monitor first (one program per serial port).
No 12 V needed: only MIMIC 1/0 is sent, nothing moves.

Steps: turn J1 back and forth, then J2 ... J5, then flip the suction switch a few times. For each
step the input that moves the most (and clearly more than any other) is taken for that role. The
result goes to settings.json "master"."channel_map"; master_sim.py and master_monitor.py use it, so
wires plugged into other inputs work without re-flashing. Remaining input = vref.

Also warns about wiring faults it can see:
  - nothing moves while a joint is turned: the pot's middle pin (wiper) is not on any input, or
    the pot has no 3V3/GND
  - an input that sits at 3.3 V or 0 V the whole time: a pot end pin (3V3/GND) is on that input
  - a pot that reaches the end of its range while turned: re-fit it so home sits mid-travel
"""
import collections
import sys
import time
from pathlib import Path

from serial.tools import list_ports
from PySide6.QtCore import QTimer
from PySide6.QtGui import QColor, QFont, QPainter
from PySide6.QtWidgets import (QApplication, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout,
                               QWidget)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from armapp import settings as cfg  # noqa: E402
from armapp.master_link import Link, switch_to, to_arm_app  # noqa: E402
from armapp.master_filter import ADS_INPUTS, DEFAULT_MAP, ROLES, channel_map, explain_bus  # noqa: E402

FULL = 26400                 # counts at 3.3 V
RAIL = 0.02 * FULL           # within 2 % of 0 V / 3.3 V = "at the rail"
STEPS = [("J1", "Xoay ĐẾ (J1) qua lại vài lần, càng rộng càng tốt."),
         ("J2", "Xoay VAI (J2) qua lại vài lần."),
         ("J3", "Xoay KHUỶU (J3) qua lại vài lần."),
         ("J4", "Xoay CỔ TAY (J4) qua lại vài lần."),
         ("J5", "Xoay ĐẦU XOAY (J5) qua lại vài lần."),
         ("công tắc", "Gạt CÔNG TẮC hút bật / tắt 3 lần.")]
MIN_MOVE = {"công tắc": 8000}    # counts a role's input must move to count; pots: 1500 (~17 deg)
MIN_MOVE_POT = 1500
CLEAR = 3.0                  # winner must move this many times more than the runner-up
MIN_TIME = 2.0               # s in a step before it can be accepted


def find_port():
    for p in list_ports.comports():
        if "303A" in (p.hwid or "").upper():
            return p.device
    ports = [p.device for p in list_ports.comports()]
    return ports[0] if ports else "COM4"


class Bar(QWidget):
    def __init__(self):
        super().__init__()
        self.v = None
        self.lo = self.hi = None
        self.hot = False
        self.setMinimumSize(260, 18)

    def paintEvent(self, _):
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#222831"))
        if self.lo is not None:
            x0, x1 = int(self.lo / FULL * w), int(self.hi / FULL * w)
            p.fillRect(x0, 0, max(2, x1 - x0), h, QColor("#3d4f63"))
        if self.v is not None:
            x = int(max(0, min(1, self.v / FULL)) * w)
            p.fillRect(x - 2, 0, 4, h, QColor("#f0b429" if self.hot else "#58a6ff"))


class Pins(QWidget):
    def __init__(self, port):
        super().__init__()
        self.setWindowTitle(f"Nhận diện chân tay master — {port}")
        self.setStyleSheet("QWidget{background:#14171c;color:#e6e6e6} QPushButton{padding:6px 14px}")
        self.port = port
        self.link = Link(port)
        self.buf = b""
        self.last_ok = 0.0
        self.last_ask = 0.0
        self.err = ""
        self.now_v = [None] * 7
        self.win = [collections.deque(maxlen=3) for _ in range(7)]   # median of 3 drops lone spikes
        self.all_lo = [None] * 7       # since the window opened
        self.all_hi = [None] * 7
        self.step = -1                 # -1: not started; len(STEPS): done
        self.t_step = 0.0
        self.lo = [None] * 7           # this step only
        self.hi = [None] * 7
        self.found = {}                # role -> input index
        self.notes = {}                # role -> warning text
        self.t_done = None

        big = QFont()
        big.setPointSize(14)
        mono = QFont("Consolas")
        mono.setPointSize(12)
        self.status = QLabel("Đang chờ dữ liệu…")
        self.status.setWordWrap(True)
        self.task = QLabel("Bấm \"Bắt đầu\". Mỗi bước xoay đúng 1 khớp, các khớp khác để yên.")
        self.task.setFont(big)
        self.task.setWordWrap(True)
        grid = QGridLayout()
        for c, t in enumerate(["Đầu vào ADS", "Số đo", "Điện áp", "0 V … 3,3 V (vùng xám: tầm đã thấy)",
                               "Xoay trong bước này", "Đang là"]):
            lab = QLabel(t)
            lab.setStyleSheet("color:#8b949e")
            grid.addWidget(lab, 0, c)
        self.rows = []
        for i, n in enumerate(ADS_INPUTS):
            labs = [QLabel(n), QLabel("–"), QLabel("–"), Bar(), QLabel("–"), QLabel("–")]
            labs[0].setFont(big)
            for lab in (labs[1], labs[2], labs[4], labs[5]):
                lab.setFont(mono)
            for c, wdg in enumerate(labs):
                grid.addWidget(wdg, i + 1, c)
            self.rows.append(labs)
        self.result = QLabel()
        self.result.setWordWrap(True)
        self.result.setFont(mono)
        self.b_start = QPushButton("Bắt đầu")
        self.b_start.clicked.connect(self.start)
        self.b_redo = QPushButton("Làm lại bước này")
        self.b_redo.clicked.connect(self.redo)
        self.b_skip = QPushButton("Bỏ qua bước này")
        self.b_skip.clicked.connect(self.skip)
        self.b_save = QPushButton("Lưu vào settings.json")
        self.b_save.clicked.connect(self.save)
        self.b_save.setEnabled(False)
        btns = QHBoxLayout()
        for b in (self.b_start, self.b_redo, self.b_skip):
            btns.addWidget(b)
        btns.addStretch()
        btns.addWidget(self.b_save)
        b_restart = QPushButton("Khởi động lại kết nối")
        b_restart.setToolTip("Mở lại cổng, gỡ + quét lại bus I2C, đọc lại từ đầu (giữ các khớp đã nhận)")
        b_restart.clicked.connect(self.restart)
        b_sim = QPushButton("Mở mô phỏng tay máy")
        b_sim.clicked.connect(lambda: switch_to("master_sim.py", self.port, self))
        btns2 = QHBoxLayout()
        btns2.addWidget(b_restart)
        btns2.addStretch()
        btns2.addWidget(b_sim)
        b_app = QPushButton("Về điều khiển Xbox")
        b_app.setToolTip("Đóng cửa sổ này, mở app tay máy (tay cầm Xbox) trên cùng cổng")
        b_app.clicked.connect(lambda: to_arm_app(self.port, self))
        btns2.addWidget(b_app)
        cur = channel_map(cfg.load())
        self.cur = cur
        now_map = ", ".join(f"{ROLES[r]}={ADS_INPUTS[cur[r]]}" for r in range(6))
        hint = QLabel(f"Đang lưu: {now_map}")
        hint.setStyleSheet("color:#8b949e")
        hint.setWordWrap(True)
        lay = QVBoxLayout(self)
        lay.addWidget(self.status)
        lay.addWidget(self.task)
        lay.addLayout(grid)
        lay.addLayout(btns)
        lay.addLayout(btns2)
        lay.addWidget(self.result)
        lay.addWidget(hint)
        lay.addStretch()
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1100, avail.width() - 40), min(640, avail.height() - 40))
        self.timer = QTimer(self, interval=30, timeout=self.poll)
        self.timer.start()

    # ---------- steps ----------

    def start(self):
        self.found.clear()
        self.notes.clear()
        self.b_save.setEnabled(False)
        self.go(0)

    def go(self, n):
        self.step = n
        self.t_step = time.monotonic()
        self.t_done = None
        self.lo = [None] * 7
        self.hi = [None] * 7
        if n >= len(STEPS):
            self.task.setText("Xong. Xem kết quả bên dưới rồi bấm \"Lưu vào settings.json\".")
            self.b_save.setEnabled(True)
        else:
            self.task.setText(f"Bước {n + 1}/{len(STEPS)}: {STEPS[n][1]}")
        self.show_result()

    def redo(self):
        if 0 <= self.step < len(STEPS):
            self.found.pop(STEPS[self.step][0], None)
            self.notes.pop(STEPS[self.step][0], None)
            self.go(self.step)
        elif self.step >= len(STEPS) and self.found:  # after the end: redo the last step
            role = STEPS[-1][0]
            self.found.pop(role, None)
            self.go(len(STEPS) - 1)

    def skip(self):
        if 0 <= self.step < len(STEPS):
            self.notes[STEPS[self.step][0]] = "bỏ qua"
            self.go(self.step + 1)

    def free_inputs(self):
        used = set(self.found.values())
        return [i for i in range(7) if i not in used]

    def check_step(self, now):
        if not 0 <= self.step < len(STEPS) or self.t_done is not None:
            return
        role, _ = STEPS[self.step]
        need = MIN_MOVE.get(role, MIN_MOVE_POT)
        moves = sorted(((self.span(i), i) for i in self.free_inputs()), reverse=True)
        if not moves or now - self.t_step < MIN_TIME:
            return
        best, i = moves[0]
        second = moves[1][0] if len(moves) > 1 else 0
        if best >= need and best >= CLEAR * max(second, 1):
            self.found[role] = i
            note = []
            if role != "công tắc" and (self.lo[i] <= RAIL or self.hi[i] >= FULL - RAIL):
                note.append("chạm đầu hành trình khi xoay: lắp lại trục cho home nằm giữa hành trình")
            if note:
                self.notes[role] = "; ".join(note)
            self.t_done = now
            self.task.setText(f"{role} = {ADS_INPUTS[i]}  ✓   (để yên, sang bước sau…)")
        elif now - self.t_step > 12:
            if best < need:
                self.task.setText(f"Bước {self.step + 1}: {STEPS[self.step][1]}\nChưa thấy đầu vào nào thay đổi đủ "
                                  f"(cần > {need} số đo). Nếu đang xoay mà không cột nào chạy: chân GIỮA của chiết áp "
                                  "chưa nối vào ADS, hoặc chiết áp chưa có 3V3/GND.")
            else:
                self.task.setText(f"Bước {self.step + 1}: {STEPS[self.step][1]}\nCó 2 đầu vào cùng thay đổi "
                                  f"({ADS_INPUTS[i]} và {ADS_INPUTS[moves[1][1]]}): chỉ xoay 1 khớp, giữ yên "
                                  "khớp khác, rồi bấm \"Làm lại bước này\". Nếu vẫn vậy: hai dây đang chạm nhau.")

    def span(self, i):
        return 0 if self.lo[i] is None else self.hi[i] - self.lo[i]

    def final_map(self):
        """7 input indexes in role order; roles not found take the left-over inputs in order."""
        left = [i for i in DEFAULT_MAP if i not in self.found.values()]
        out = []
        for r in ROLES:
            out.append(self.found[r] if r in self.found else left.pop(0))
        return out

    def show_result(self):
        lines = []
        for role, _ in STEPS:
            if role in self.found:
                s = f"{role:9s} = {ADS_INPUTS[self.found[role]]}"
                if self.cur[ROLES.index(role)] != self.found[role]:
                    s += f"   (trước: {ADS_INPUTS[self.cur[ROLES.index(role)]]})"
            else:
                s = f"{role:9s} = ?"
            if role in self.notes:
                s += f"   ⚠ {self.notes[role]}"
            lines.append(s)
        for i in range(7):  # inputs stuck at a rail since the window opened: an end pin is on them
            if self.all_lo[i] is None or i in self.found.values():
                continue
            if self.all_lo[i] >= FULL - RAIL:
                lines.append(f"⚠ {ADS_INPUTS[i]} luôn ở 3,3 V: có thể đang cắm chân 3V3 / chân đầu chiết áp vào đây.")
        self.result.setText("\n".join(lines))

    def save(self):
        m = self.final_map()
        s = cfg.load()
        master = s.get("master") or {}
        changed = master.get("channel_map", DEFAULT_MAP) != m
        master["channel_map"] = m
        if changed and master.get("home_counts"):
            master["home_counts"] = None  # old pot readings belong to other inputs now
        s["master"] = master
        cfg.save(s)
        self.cur = m
        self.task.setText("Đã lưu." + (" Bảng chân thay đổi nên home cũ đã xóa: mở master_sim.py, đặt tay master "
                                       "về tư thế home, bấm \"Ghi chiết áp\"." if changed else " Không đổi gì."))
        self.b_save.setEnabled(False)

    # ---------- serial ----------

    def restart(self):
        """Start reading again: reopen the port, recover + re-scan I2C, forget readings (keep found roles)."""
        self.buf = b""
        self.err = ""
        self.last_ok = 0.0
        self.last_ask = time.monotonic()  # restart() already turns the stream on
        self.now_v = [None] * 7
        self.win = [collections.deque(maxlen=3) for _ in range(7)]
        self.all_lo = [None] * 7
        self.all_hi = [None] * 7
        self.link.restart()
        if 0 <= self.step < len(STEPS):
            self.go(self.step)  # this step's movement starts over too

    def poll(self):
        self.buf += self.link.read()
        now = time.monotonic()
        if self.link.ser is not None and now - self.last_ok > 1.0 and now - self.last_ask > 1.0:
            self.link.write(b"MIMIC 1\n")
            self.last_ask = now
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").strip()
            if self.link.note_line(ln):
                continue
            if explain_bus(ln):
                self.err = explain_bus(ln)
            elif ln.startswith("A ERR") and not self.err.startswith("Dây"):
                self.err = ln
                continue
            if not ln.startswith("A "):
                continue
            try:
                vals = [int(v) for v in ln.split()[1:8]]
            except ValueError:
                continue
            if len(vals) < 7:
                continue
            self.last_ok = now
            for i, v in enumerate(vals):
                if v < 0:
                    continue
                self.win[i].append(v)
                med = sorted(self.win[i])[len(self.win[i]) // 2]
                self.now_v[i] = med
                self.all_lo[i] = med if self.all_lo[i] is None else min(self.all_lo[i], med)
                self.all_hi[i] = med if self.all_hi[i] is None else max(self.all_hi[i], med)
                if 0 <= self.step < len(STEPS) and self.t_done is None:
                    self.lo[i] = med if self.lo[i] is None else min(self.lo[i], med)
                    self.hi[i] = med if self.hi[i] is None else max(self.hi[i], med)
        self.check_step(now)
        if self.t_done is not None and now - self.t_done > 1.2:
            self.go(self.step + 1)
        self.render(now)

    def render(self, now):
        i2c = f"   Kiểm tra I2C: {self.link.i2c}" if self.link.i2c else ""
        if self.link.status():
            self.status.setText(self.link.status())
            self.status.setStyleSheet("color:#ff7b72")
        elif now - self.last_ok < 0.3:
            self.status.setText("Đang nhận dữ liệu từ 2 ADS1115." + i2c)
            self.status.setStyleSheet("color:#3fb950")
        else:
            self.status.setText("Không có dữ liệu. " + (f"Board báo: {self.err}. " if self.err else "")
                                + "Bấm \"Khởi động lại kết nối\"; vẫn không được thì kiểm tra dây I2C, cáp USB, "
                                "và đã đóng app khác chưa." + i2c)
            self.status.setStyleSheet("color:#ff7b72")
        role_of = {v: r for r, v in self.found.items()}
        for i, (_, val, volt, bar, mv, who) in enumerate(self.rows):
            v = self.now_v[i]
            val.setText("–" if v is None else f"{v:6d}")
            volt.setText("–" if v is None else f"{v * 4.096 / 32768:4.2f} V")
            bar.v, bar.lo, bar.hi = v, self.all_lo[i], self.all_hi[i]
            sp = self.span(i)
            bar.hot = sp > MIN_MOVE_POT and self.t_done is None
            bar.update()
            mv.setText(f"{sp / 88:5.0f}°" if self.lo[i] is not None else "–")
            mv.setStyleSheet("color:#f0b429" if bar.hot else "")
            who.setText(role_of.get(i, ""))
        self.show_result()

    def closeEvent(self, e):
        self.link.close()
        super().closeEvent(e)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    app = QApplication(sys.argv)
    w = Pins(port)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
