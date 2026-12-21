"""Plug the master's I2C wires back one at a time; each step is judged ĐẠT / HỎNG by itself.

Run:  python tools/master_i2ccheck.py [COM4]
Close the other master tools first (one program per serial port). USB only.

Every CHECK_S seconds it sends the board's I2C command. The board answers
  I2C lines: SDA(GPIO6) <open|ok|LOW>, SCL(GPIO7) <open|ok|LOW>
  I2C 0x49 0x4A | I2C NONE
(open: nothing on the wire; ok: a module's pull-up is there; LOW: held at 0 V = short to GND, a
wire on ADDR/GND, or a module without 3V3). Each step says what the answer must be; a step is ĐẠT
after PASS_COUNT matching answers in a row, HỎNG at once on an answer that points at a wiring fault.
"""
import sys
import time
from pathlib import Path

from serial.tools import list_ports
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

sys.path.insert(0, str(Path(__file__).resolve().parent))
from armapp.master_link import Link, switch_to  # noqa: E402

CHECK_S = 1.5
PASS_COUNT = 2
PIN_ORDER = "VDD GND SCL SDA ADDR ALRT A0 A1 A2 A3"
COL = {"ok": "#3fb950", "open": "#8b949e", "LOW": "#ff7b72", "?": "#6e7681"}
MEAN = {"ok": "ok (có module, có điện trở kéo lên)",
        "open": "hở (chưa nối gì)",
        "LOW": "BỊ KÉO XUỐNG 0 V",
        "?": "chưa có kết quả"}
PASS, FAIL, WAIT = "ĐẠT", "HỎNG", "CHỜ"
VCOL = {PASS: "#3fb950", FAIL: "#ff7b72", WAIT: "#f0b429", None: "#6e7681"}


def low_msg(name, step_wire):
    pin = "GPIO6" if name == "SDA" else "GPIO7"
    return (f"{name} ({pin}) bị kéo xuống 0 V. {step_wire}Dây {pin} đang chạm GND hoặc cắm nhầm vào chân "
            f"ADDR / GND của module (thứ tự chân: {PIN_ORDER}). Rút dây vừa nối ra: phải về lại bước trước.")


def check_bare(sda, scl, dev):
    """Nothing of the bus plugged into the ESP32 (steps 1, 2)."""
    if sda == "LOW" or scl == "LOW":
        bad = [n for n, s in (("SDA", sda), ("SCL", scl)) if s == "LOW"]
        return FAIL, (f"{' và '.join(bad)} bị kéo xuống 0 V dù chưa nối dây I2C nào: còn dây nào đang cắm vào "
                      "GPIO6/GPIO7, hoặc chân ESP32 chạm GND trên mạch.")
    if sda == "ok" or scl == "ok":
        return FAIL, "Đã thấy module trên dây I2C: bước này chưa được nối SDA/SCL. Rút dây khỏi GPIO6/GPIO7."
    return PASS, "SDA hở, SCL hở: đúng."


def check_scl(sda, scl, dev):
    if scl == "LOW":
        return FAIL, low_msg("SCL", "")
    if sda == "LOW":
        return FAIL, low_msg("SDA", "Bước này chưa nối SDA mà SDA đã 0 V: ")
    if scl == "open":
        return WAIT, ("SCL vẫn hở: module chưa có nguồn (đo VDD–GND trên chân module phải ≈ 3,3 V; bước 2 "
                      "không kiểm được nguồn vì chưa nối SCL/SDA), hoặc dây GPIO7 chưa tiếp xúc (cắm chặt lại, "
                      "kiểm tra mối hàn).")
    if sda == "ok":
        return FAIL, "SDA cũng ok dù chưa nối: dây SDA đã cắm sẵn ở đâu đó, rút ra để thử riêng SCL."
    return PASS, "SCL ok, SDA hở: đúng. Dây GPIO7 → SCL tốt."


def check_sda(sda, scl, dev):
    if sda == "LOW":
        return FAIL, low_msg("SDA", "")
    if scl == "LOW":
        return FAIL, low_msg("SCL", "")
    if sda == "open" and scl == "open":
        return FAIL, ("Cả SDA và SCL đều hở (bước 3 SCL đã ok): module MẤT NGUỒN. Điện trở kéo lên trên module "
                      "nối vào VDD, mất 3V3/GND là cả hai dây thành hở. Đo VDD–GND ngay trên chân module: phải "
                      "≈ 3,3 V. Không có: dây 3V3 hoặc GND tuột / tiếp xúc kém (lúc cắm dây SDA chạm làm lỏng).")
    if sda == "open":
        return WAIT, "SDA vẫn hở: dây GPIO6 chưa tiếp xúc (cắm chặt lại, kiểm tra mối hàn)."
    if scl == "open":
        return FAIL, "SCL lại hở: dây SCL của bước trước bị tuột. Cắm lại."
    if "0x4A" in dev:
        extra = f" (thấy thêm {' '.join(a for a in dev if a != '0x4A')}: còn module khác đang nối)" if len(dev) > 1 else ""
        return PASS, "SDA ok, SCL ok, module 0x4A trả lời: đúng." + extra
    if "0x49" in dev:
        return FAIL, "Module trả lời ở 0x49, không phải 0x4A: chân ADDR đang nối 3V3, phải nối SDA."
    if "0x4B" in dev:
        return FAIL, "Module trả lời ở 0x4B: chân ADDR đang nối SCL, phải nối SDA (chân ngay cạnh)."
    if "0x48" in dev:
        return FAIL, "Module trả lời ở 0x48: chân ADDR đang nối GND, phải nối SDA."
    return WAIT, ("Hai dây ok nhưng không module nào trả lời: SDA và SCL có thể đang đổi chỗ cho nhau "
                  "(GPIO6 phải vào SDA, GPIO7 vào SCL), hoặc module hỏng.")


def check_both(sda, scl, dev):
    if sda == "LOW":
        return FAIL, low_msg("SDA", "Có thể dây SDA của module 0x49 cắm vào ADDR / GND. ")
    if scl == "LOW":
        return FAIL, low_msg("SCL", "Có thể dây SCL của module 0x49 cắm nhầm. ")
    if sda == "open" or scl == "open":
        return FAIL, "SDA hoặc SCL lại hở: dây của module 0x4A bị tuột khi nối 0x49. Cắm lại."
    if "0x4A" in dev and "0x49" in dev:
        return PASS, "Thấy cả 0x4A và 0x49: bus I2C xong."
    if "0x4A" in dev and len(dev) == 1:
        return WAIT, ("Chỉ thấy 0x4A. Module 0x49: kiểm tra VDD→3V3, GND, ADDR→3V3 (không phải GND), "
                      "SDA/SCL chung với 0x4A và đúng thứ tự chân.")
    if "0x4A" not in dev and "0x49" in dev:
        return FAIL, "Mất 0x4A khi nối 0x49: dây của 0x4A bị tuột, hoặc cả hai module cùng ADDR→3V3."
    if not dev:
        return FAIL, ("Không module nào trả lời sau khi nối 0x49: dây SDA/SCL của 0x49 đổi chỗ cho nhau, "
                      "hoặc hai module trùng địa chỉ (ADDR giống nhau).")
    return WAIT, f"Thấy {' '.join(dev)}: chưa đúng 0x4A + 0x49, xem lại chân ADDR của từng module."


STEPS = [
    ("Rút hết dây khỏi ESP32", "Không dây nào cắm vào GPIO6, GPIO7.", "SDA hở, SCL hở", check_bare),
    ("Cấp nguồn module 0x4A", "Nối module 0x4A: VDD→3V3, GND→GND, ADDR→chân SDA ngay trên module. "
     "CHƯA nối dây SDA/SCL tới ESP32.",
     "SDA hở, SCL hở", check_bare),
    ("Nối SCL", "Nối dây GPIO7 → chân SCL của module 0x4A.", "SCL ok, SDA hở", check_scl),
    ("Nối SDA", "Nối dây GPIO6 → chân SDA của module 0x4A.", "SDA ok, SCL ok, thấy 0x4A", check_sda),
    ("Nối module 0x49", "Nối module 0x49: VDD→3V3, GND→GND, ADDR→3V3, SCL và SDA nối chung với 0x4A.",
     "thấy 0x4A và 0x49", check_both),
]


def find_port():
    for p in list_ports.comports():
        if "303A" in (p.hwid or "").upper():
            return p.device
    ports = [p.device for p in list_ports.comports()]
    return ports[0] if ports else "COM4"


def parse_line(text, name):
    """'SDA(GPIO6) open, SCL(GPIO7) ok' -> state of name."""
    for part in text.split(","):
        part = part.strip()
        if part.startswith(name):
            st = part.split()[-1]
            return st if st in COL else "?"
    return "?"


class I2cCheck(QWidget):
    def __init__(self, port):
        super().__init__()
        self.setWindowTitle(f"Thử chân I2C tay master — {port}")
        self.setStyleSheet("QWidget{background:#14171c;color:#e6e6e6} QPushButton{padding:8px 16px}")
        self.port = port
        self.link = Link(port)
        self.buf = b""
        self.t_ask = 0.0
        self.t_answer = 0.0
        self.lines = ""
        self.pending_lines = None
        self.found = []
        self.stuck = ""
        self.started = False
        self.step = 0
        self.streak = 0
        self.result = [None] * len(STEPS)      # per step: PASS / FAIL / None
        self.why = ""
        self.verdict = None

        huge = QFont()
        huge.setPointSize(24)
        huge.setBold(True)
        large = QFont()
        large.setPointSize(16)
        big = QFont()
        big.setPointSize(13)

        side = QGridLayout()
        self.step_labels = []
        for i, (name, *_rest) in enumerate(STEPS):
            lab = QLabel()
            lab.setFont(big)
            lab.setCursor(Qt.PointingHandCursor)
            lab.mousePressEvent = lambda _e, i=i: self.go(i)
            side.addWidget(lab, i, 0)
            self.step_labels.append(lab)
        side.setRowStretch(len(STEPS), 1)

        self.title = QLabel()
        self.title.setFont(huge)
        self.todo = QLabel()
        self.todo.setFont(large)
        self.todo.setWordWrap(True)
        self.expect = QLabel()
        self.expect.setFont(big)
        self.expect.setStyleSheet("color:#8b949e")
        self.badge = QLabel()
        self.badge.setFont(huge)
        self.badge.setAlignment(Qt.AlignCenter)
        self.badge.setMinimumHeight(70)
        self.why_l = QLabel()
        self.why_l.setFont(large)
        self.why_l.setWordWrap(True)
        self.sda = QLabel()
        self.scl = QLabel()
        self.dev = QLabel()
        for lab in (self.sda, self.scl, self.dev):
            lab.setFont(big)
        self.raw = QLabel()
        self.raw.setStyleSheet("color:#6e7681")
        self.raw.setWordWrap(True)
        tip = QLabel(f"Rút USB trước khi cắm / rút dây, cắm lại USB sau đó (cửa sổ tự nối lại). "
                     f"Thứ tự chân module ADS1115: {PIN_ORDER}.")
        tip.setStyleSheet("color:#8b949e")
        tip.setWordWrap(True)

        self.b_back = QPushButton("← Bước trước")
        self.b_back.clicked.connect(lambda: self.go(self.step - 1))
        self.b_next = QPushButton("Bước tiếp →")
        self.b_next.setFont(big)
        self.b_next.clicked.connect(lambda: self.go(self.step + 1))
        self.b_again = QPushButton("Thử lại bước này")
        self.b_again.clicked.connect(lambda: self.go(self.step))
        self.b_pots = QPushButton("Mở Test từng chiết áp")
        self.b_pots.clicked.connect(lambda: switch_to("master_pottest.py", self.port, self))
        btns = QHBoxLayout()
        btns.addWidget(self.b_back)
        btns.addWidget(self.b_again)
        btns.addStretch()
        btns.addWidget(self.b_pots)
        btns.addWidget(self.b_next)

        main = QVBoxLayout()
        main.addWidget(self.title)
        main.addWidget(self.todo)
        main.addWidget(self.expect)
        main.addWidget(self.badge)
        main.addWidget(self.why_l)
        main.addSpacing(10)
        main.addWidget(self.sda)
        main.addWidget(self.scl)
        main.addWidget(self.dev)
        main.addWidget(self.raw)
        main.addStretch()
        main.addWidget(tip)
        main.addLayout(btns)
        lay = QHBoxLayout(self)
        lay.addLayout(side, 1)
        lay.addLayout(main, 3)
        self.resize(1150, 680)
        self.go(0)
        self.timer = QTimer(self, interval=50, timeout=self.poll)
        self.timer.start()

    def go(self, i):
        if not 0 <= i < len(STEPS):
            return
        self.step = i
        self.streak = 0
        self.verdict, self.why = None, "Đang chờ kết quả kiểm tra…"
        self.result[i] = None
        self.t_answer = 0.0           # judge only answers that arrive from now on
        self.render(time.monotonic())

    def judge(self):
        """One fresh board answer arrived."""
        sda, scl = parse_line(self.lines, "SDA"), parse_line(self.lines, "SCL")
        v, why = STEPS[self.step][3](sda, scl, self.found)
        self.streak = self.streak + 1 if v == PASS else 0
        if v == PASS and self.streak < PASS_COUNT:
            v, why = WAIT, why + "  (kiểm tra lại lần nữa…)"
        self.verdict, self.why = v, why
        if v == PASS:
            self.result[self.step] = PASS
        elif v == FAIL:
            self.result[self.step] = FAIL

    def poll(self):
        now = time.monotonic()
        self.buf += self.link.read()
        if self.link.ser is None:
            self.started = False
        elif now - self.t_ask > CHECK_S:
            if not self.started:
                self.link.write(b"MIMIC 0\n")   # no stream: only the check's answers
                self.started = True
            self.link.write(b"I2C\n")
            self.t_ask = now
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").strip()
            if ln.startswith("I2C lines:"):
                self.pending_lines = ln[len("I2C lines:"):].strip()
                self.stuck = ""
            elif ln.startswith("I2C bus"):
                self.stuck = ln
            elif (ln.startswith("I2C 0x") or ln.startswith("I2C NONE")) and self.pending_lines is not None:
                self.lines = self.pending_lines
                self.pending_lines = None
                self.found = [] if "NONE" in ln else ln.split()[1:]
                self.t_answer = now
                self.judge()
        self.render(now)

    def render(self, now):
        name, todo, expect, _ = STEPS[self.step]
        self.title.setText(f"Bước {self.step + 1}/{len(STEPS)}: {name}")
        self.todo.setText(todo)
        self.expect.setText(f"Phải thấy: {expect}")
        for i, lab in enumerate(self.step_labels):
            r = self.result[i]
            mark = {PASS: "✔", FAIL: "✘"}.get(r, "•")
            cur = i == self.step
            lab.setText(f"{mark} {i + 1}. {STEPS[i][0]}" + ("   ◀" if cur else ""))
            lab.setStyleSheet(f"color:{VCOL[r] if r else ('#e6e6e6' if cur else '#6e7681')};"
                              f"font-weight:{'bold' if cur else 'normal'}")
        fresh = now - self.t_answer < CHECK_S * 2.5
        if not fresh:
            msg = self.link.status() or "Chờ board trả lời… (USB đã cắm? các app khác đã đóng?)"
            self.badge.setText("…")
            self.badge.setStyleSheet("color:#6e7681")
            self.why_l.setText(msg if self.verdict is None else self.why)
            self.why_l.setStyleSheet("color:#8b949e")
        else:
            v = self.verdict or WAIT
            self.badge.setText(v)
            self.badge.setStyleSheet(f"color:#14171c;background:{VCOL[v]};border-radius:8px")
            self.why_l.setText(self.why)
            self.why_l.setStyleSheet(f"color:{VCOL[v]}")
        for lab, n in ((self.sda, "SDA"), (self.scl, "SCL")):
            st = parse_line(self.lines, n) if fresh else "?"
            lab.setText(f"{n} ({'GPIO6' if n == 'SDA' else 'GPIO7'}): {MEAN[st]}")
            lab.setStyleSheet(f"color:{COL[st]}")
        self.dev.setText("Module trả lời: " + ((" ".join(self.found) or "không có") if fresh else "–"))
        self.raw.setText(f"Board: {self.lines}   {self.stuck}" if fresh else "")
        passed = self.result[self.step] == PASS
        self.b_next.setEnabled(passed and self.step < len(STEPS) - 1)
        self.b_back.setEnabled(self.step > 0)
        self.b_pots.setVisible(self.step == len(STEPS) - 1 and passed)
        self.b_next.setVisible(self.step < len(STEPS) - 1)

    def closeEvent(self, e):
        self.link.close()
        super().closeEvent(e)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    app = QApplication(sys.argv)
    w = I2cCheck(port)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
