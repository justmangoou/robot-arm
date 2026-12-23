"""Master arm monitor: live view of the 5 pots and the suction switch (board command MIMIC 1).

Run:  python tools/master_monitor.py [COM4] [--log file.csv]
Close the arm app first (only one program can hold the serial port).
Shows per joint: raw ADC count, voltage, a bar over the pot's travel, noise over the last
second and the lowest/highest value seen (turn each joint end to end to see its range).
"""
import argparse
import collections
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter
sys.path.insert(0, str(Path(__file__).resolve().parent))
from armapp import settings as cfg  # noqa: E402
from armapp.master_filter import COUNTS_PER_DEG, BaseRatio, MasterFilter, apply_map, channel_map, explain_bus  # noqa: E402
from PySide6.QtWidgets import (QApplication, QGridLayout, QLabel, QPushButton, QWidget,
                               QHBoxLayout, QVBoxLayout)

FULL = 26400          # counts at 3.3 V (ADS1115, +-4.096 V range)
VOLT = 4.096 / 32768  # V per count
NOISY = 90            # counts (~1 deg of a 300 deg pot): above this the noise shows red
NAMES = ["J1 đế", "J2 vai", "J3 khuỷu", "J4 cổ tay", "J5 xoay"]


def find_port():
    for p in list_ports.comports():
        if "303A" in (p.hwid or "").upper():
            return p.device
    ports = [p.device for p in list_ports.comports()]
    return ports[0] if ports else "COM4"


class Bar(QWidget):
    """Horizontal bar 0..FULL with the current value and the min..max seen."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 26)
        self.value = self.lo = self.hi = None

    def paintEvent(self, _):
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#20242c"))
        x = lambda v: int(max(0, min(FULL, v)) / FULL * (w - 1))
        if self.lo is not None:
            p.fillRect(x(self.lo), 4, max(2, x(self.hi) - x(self.lo)), h - 8, QColor("#3b4f6b"))
        if self.value is not None:
            p.fillRect(0, 9, x(self.value), h - 18, QColor("#5fa8ff"))
            p.fillRect(x(self.value) - 2, 0, 4, h, QColor("#ffffff"))
        for frac in (0.05, 0.95):  # near the ends: the pot is at the end of its travel
            p.setPen(QColor("#ff7b72"))
            p.drawLine(int(frac * w), 0, int(frac * w), h)


class Monitor(QWidget):
    def __init__(self, port, log):
        super().__init__()
        self.setWindowTitle(f"Tay master — {port}")
        # DTR/RTS off before opening: on the ESP32-C3's USB port they can reset the board, and a
        # reset in the middle of an I2C read leaves an ADS1115 holding the bus.
        self.ser = serial.Serial(None, 115200, timeout=0)
        self.ser.port = port
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        time.sleep(0.3)
        self.ser.write(b"MIMIC 1\n")
        self.buf = b""
        self.log = open(log, "w", encoding="utf-8", buffering=1) if log else None
        if self.log:
            self.log.write("t,j1,j2,j3,j4,j5,sw,vref\n")
        self.t0 = time.monotonic()
        self.hist = [collections.deque() for _ in range(7)]
        self.filt = MasterFilter()
        self.ratio = BaseRatio()
        self.cmap = channel_map(cfg.load())  # which ADS input is which joint (tools/master_pins.py)
        self.fhist = [collections.deque() for _ in range(5)]  # filtered, same 1 s window
        self.lo = [None] * 7
        self.hi = [None] * 7
        self.lines = collections.deque()
        self.last_ok = 0.0
        self.last_ask = time.monotonic()
        self.err = ""

        big = QFont()
        big.setPointSize(13)
        mono = QFont("Consolas")
        mono.setPointSize(12)
        self.setStyleSheet("QWidget{background:#14171c;color:#e6e6e6} QPushButton{padding:6px 14px}")
        grid = QGridLayout()
        for c, t in enumerate(["Khớp", "Số đo thô", "Điện áp", "Tầm (min…max đã thấy)", "Rung thô 1 s", "Đã xoay", "Góc sau lọc", "Rung sau lọc"]):
            lab = QLabel(t)
            lab.setStyleSheet("color:#8b949e")
            grid.addWidget(lab, 0, c)
        self.rows = []
        for i, n in enumerate(NAMES):
            name = QLabel(n)
            name.setFont(big)
            val, volt, noise, span, fang, fnoise = (QLabel("–") for _ in range(6))
            for lab in (val, volt, noise, span, fang, fnoise):
                lab.setFont(mono)
            bar = Bar()
            for c, wdg in enumerate((name, val, volt, bar, noise, span, fang, fnoise)):
                grid.addWidget(wdg, i + 1, c)
            self.rows.append((val, volt, bar, noise, span, fang, fnoise))

        self.sw = QLabel("Công tắc: –")
        self.sw.setFont(big)
        self.status = QLabel("Đang chờ dữ liệu…")
        self.status.setFont(big)
        reset = QPushButton("Xóa min/max")
        reset.clicked.connect(self.reset)
        bottom = QHBoxLayout()
        bottom.addWidget(self.sw)
        bottom.addStretch()
        bottom.addWidget(reset)
        note = QLabel("Vạch đỏ: 5 % và 95 % của 3,3 V. Số nằm ngoài hai vạch = chiết áp đang ở sát đầu hành trình "
                      "(hoặc dây giữa chạm 3V3/GND). Nhiễu đỏ: > ~1°.")
        note.setStyleSheet("color:#8b949e")
        note.setWordWrap(True)
        lay = QVBoxLayout(self)
        lay.addWidget(self.status)
        lay.addLayout(grid)
        lay.addLayout(bottom)
        lay.addWidget(note)
        self.resize(980, 380)

        self.timer = QTimer(self, interval=30, timeout=self.poll)
        self.timer.start()

    def reset(self):
        self.lo = [None] * 7
        self.hi = [None] * 7

    def poll(self):
        try:
            self.buf += self.ser.read(8192)
        except serial.SerialException as e:
            self.status.setText(f"Mất cổng serial: {e}")
            return
        now = time.monotonic()
        if now - self.last_ok > 1.0 and now - self.last_ask > 1.0:
            self.ser.write(b"MIMIC 1\n")  # board just started or was reset: ask again
            self.last_ask = now
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").strip()
            if explain_bus(ln):
                self.err = explain_bus(ln)
            elif ln.startswith("A ERR") and not self.err.startswith("Dây"):
                self.err = ln
            elif ln.startswith("A "):
                try:
                    vals = [int(v) for v in ln.split()[1:8]]
                except ValueError:
                    continue
                if len(vals) < 7:
                    continue
                vals = self.ratio.apply(apply_map(vals, self.cmap), now)  # base: ratiometric
                self.last_ok = now
                self.lines.append(now)
                if self.log:
                    self.log.write(f"{now - self.t0:.3f}," + ",".join(map(str, vals)) + "\n")
                for i, f in enumerate(self.filt.feed(vals[:5], now)):
                    if f is not None:
                        self.fhist[i].append((now, f))
                for i, v in enumerate(vals):
                    if v < 0:
                        continue
                    self.hist[i].append((now, v))
                    self.lo[i] = v if self.lo[i] is None else min(self.lo[i], v)
                    self.hi[i] = v if self.hi[i] is None else max(self.hi[i], v)
        while self.lines and now - self.lines[0] > 1.0:
            self.lines.popleft()
        for h in self.hist + self.fhist:
            while h and now - h[0][0] > 1.0:
                h.popleft()
        self.render(now)

    def render(self, now):
        ok = now - self.last_ok < 0.3
        if ok:
            self.status.setText(f"● Đang nhận: {len(self.lines)} dòng/giây" + (f"   (lỗi gần đây: {self.err})" if self.err else ""))
            self.status.setStyleSheet("color:#3fb950")
        else:
            self.status.setText("● Mất tín hiệu" + (f": {self.err}" if self.err else " (board không gửi dòng A)"))
            self.status.setStyleSheet("color:#ff7b72")
        for i, (val, volt, bar, noise, span, fang, fnoise) in enumerate(self.rows):
            h = self.hist[i]
            if not h:
                continue
            v = h[-1][1]
            vs = [x for _, x in h]
            nz = max(vs) - min(vs)
            val.setText(f"{v:6d}")
            volt.setText(f"{v * VOLT:5.2f} V")
            noise.setText(f"{nz / COUNTS_PER_DEG:5.1f}°")
            fh = self.fhist[i]
            if fh:
                fv = [x for _, x in fh]
                fnz = (max(fv) - min(fv)) / COUNTS_PER_DEG
                fang.setText(f"{fv[-1] / COUNTS_PER_DEG:6.1f}°")
                fnoise.setText(f"{fnz:5.2f}°")
                fnoise.setStyleSheet("color:#ff7b72" if fnz > 1.0 else "color:#3fb950")
            noise.setStyleSheet("color:#ff7b72" if nz > NOISY else "color:#3fb950")
            sp = self.hi[i] - self.lo[i]
            span.setText(f"~{sp / FULL * 300:4.0f}°")
            edge = v < 0.05 * FULL or v > 0.95 * FULL
            val.setStyleSheet("color:#ff7b72" if edge else "")
            bar.value, bar.lo, bar.hi = v, self.lo[i], self.hi[i]
            bar.update()
        if self.hist[5]:
            v = self.hist[5][-1][1]
            if v > 2.0 / VOLT:
                self.sw.setText("Công tắc: HÚT")
                self.sw.setStyleSheet("color:#ffa657")
            elif v < 1.0 / VOLT:
                self.sw.setText("Công tắc: NHẢ")
                self.sw.setStyleSheet("color:#3fb950")
            else:
                self.sw.setText(f"Công tắc: ở giữa ({v * VOLT:.2f} V)")

    def closeEvent(self, e):
        try:
            self.ser.write(b"MIMIC 0\n")
            self.ser.close()
        except serial.SerialException:
            pass
        if self.log:
            self.log.close()
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default=None)
    ap.add_argument("--log", default=None, help="also write every reading to this CSV file")
    a = ap.parse_args()
    app = QApplication(sys.argv)
    w = Monitor(a.port or find_port(), a.log)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
