"""Plug the master's I2C wires back one at a time and see, every second, what the board sees.

Run:  python tools/master_i2ccheck.py [COM4]
Close the other master tools first (one program per serial port). USB only.

Every CHECK_S seconds it sends the board's I2C command and shows, big:
  SDA / SCL: open (nothing on the wire), ok (a module's pull-up is there), LOW (shorted to GND /
  module without 3V3), and which ADS1115 answered (0x48, 0x49).
The steps on screen say what each line should read after each wire is plugged in.
"""
import sys
import time
from pathlib import Path

from serial.tools import list_ports
from PySide6.QtCore import QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

sys.path.insert(0, str(Path(__file__).resolve().parent))
from armapp.master_link import Link, switch_to  # noqa: E402

CHECK_S = 1.5
COL = {"ok": "#3fb950", "open": "#8b949e", "LOW": "#ff7b72", "?": "#6e7681"}
MEAN = {"ok": "ok: có module, có điện trở kéo lên",
        "open": "hở: chưa nối gì (hoặc module chưa có 3V3)",
        "LOW": "BỊ KÉO XUỐNG 0 V: chạm GND / cắm nhầm chân (ADDR, GND)",
        "?": "chưa có kết quả"}
STEPS = """<b>Rút USB trước khi cắm mỗi dây</b>, cắm xong cắm USB lại rồi xem 2 ô bên trên (tự cập nhật).
<ol>
<li>Rút hết dây khỏi ESP32 → SDA <b>hở</b>, SCL <b>hở</b>. <span style='color:#3fb950'>(đã đạt 21/12)</span></li>
<li>Chỉ nối module <b>0x48</b>: VDD→3V3, GND→GND, ADDR→GND. Chưa nối SDA/SCL → vẫn <b>hở / hở</b>.</li>
<li>Nối dây <b>GPIO7 → chân SCL</b> của 0x48 → SCL <b>ok</b>, SDA vẫn hở. SCL ra 0 V: dây SCL cắm nhầm chân.</li>
<li>Nối dây <b>GPIO6 → chân SDA</b> của 0x48 → SDA <b>ok</b> và thấy <b>0x48</b>. SDA ra 0 V: dây SDA đang cắm vào ADDR / GND
 (thứ tự chân module: VDD GND SCL SDA ADDR ALRT A0 A1 A2 A3).</li>
<li>Nối module <b>0x49</b>: VDD→3V3, GND→GND, <b>ADDR→3V3</b>, SCL, SDA chung với 0x48 → thấy <b>0x48 0x49</b>.</li>
<li>Nối lại từng chiết áp (giữa → A0…A3), rồi mở "Test từng chiết áp".</li>
</ol>Bước nào ra 0 V: dây vừa cắm là dây lỗi. Rút nó ra, bước trước phải trở lại như cũ."""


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
            return part.split()[-1]
    return "?"


class I2cCheck(QWidget):
    def __init__(self, port):
        super().__init__()
        self.setWindowTitle(f"Thử chân I2C tay master — {port}")
        self.setStyleSheet("QWidget{background:#14171c;color:#e6e6e6} QPushButton{padding:6px 14px}")
        self.port = port
        self.link = Link(port)
        self.buf = b""
        self.t_ask = 0.0
        self.t_answer = 0.0
        self.lines = ""
        self.found = ""
        self.stuck = ""
        self.started = False
        huge = QFont()
        huge.setPointSize(22)
        huge.setBold(True)
        big = QFont()
        big.setPointSize(13)
        self.sda = QLabel()
        self.scl = QLabel()
        self.dev = QLabel()
        for lab in (self.sda, self.scl, self.dev):
            lab.setFont(huge)
        self.raw = QLabel()
        self.raw.setStyleSheet("color:#8b949e")
        self.raw.setWordWrap(True)
        steps = QLabel(STEPS)
        steps.setFont(big)
        steps.setWordWrap(True)
        b_pots = QPushButton("Mở Test từng chiết áp")
        b_pots.clicked.connect(lambda: switch_to("master_pottest.py", self.port, self))
        row = QHBoxLayout()
        row.addStretch()
        row.addWidget(b_pots)
        lay = QVBoxLayout(self)
        lay.addWidget(self.sda)
        lay.addWidget(self.scl)
        lay.addWidget(self.dev)
        lay.addWidget(self.raw)
        lay.addWidget(steps)
        lay.addStretch()
        lay.addLayout(row)
        self.resize(1000, 760)
        self.timer = QTimer(self, interval=50, timeout=self.poll)
        self.timer.start()

    def poll(self):
        now = time.monotonic()
        self.buf += self.link.read()
        if self.link.ser is not None and now - self.t_ask > CHECK_S:
            if not self.started:
                self.link.write(b"MIMIC 0\n")   # no stream: only the check's answers
                self.started = True
            self.link.write(b"I2C\n")
            self.t_ask = now
        if self.link.ser is None:
            self.started = False
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").strip()
            if ln.startswith("I2C lines:"):
                self.lines = ln[len("I2C lines:"):].strip()
                self.stuck = ""
                self.t_answer = now
            elif ln.startswith("I2C bus"):
                self.stuck = ln
            elif ln.startswith("I2C 0x") or ln.startswith("I2C NONE"):
                self.found = ln[4:].strip()
        self.render(now)

    def render(self, now):
        fresh = now - self.t_answer < CHECK_S * 2.5
        for lab, name in ((self.sda, "SDA"), (self.scl, "SCL")):
            st = parse_line(self.lines, name) if fresh else "?"
            st = st if st in COL else "?"
            pin = "GPIO6" if name == "SDA" else "GPIO7"
            lab.setText(f"{name} ({pin}):  {MEAN[st]}")
            lab.setStyleSheet(f"color:{COL[st]}")
        if not fresh:
            self.dev.setText("Module trả lời: –")
            self.dev.setStyleSheet("color:#6e7681")
            msg = self.link.status() or "Chờ board trả lời… (cắm USB, đóng các app khác)"
            self.raw.setText(msg)
            return
        ok = self.found and self.found != "NONE"
        self.dev.setText(f"Module trả lời: {self.found if ok else 'không có'}")
        self.dev.setStyleSheet(f"color:{'#3fb950' if ok else '#8b949e'}")
        self.raw.setText(f"Board: I2C lines: {self.lines}   {self.stuck}   → {self.found}")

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
