"""Serial link to the board for the master-arm tools (master_sim.py, master_pins.py).

Opens the port with DTR/RTS off (on the ESP32-C3's USB port they can reset the board), never
raises on a lost port: read() returns b"" and the port is reopened every second until it is back
(USB unplugged, board reset). restart() is the "start again" button: reopen the port, free and
re-scan the I2C bus on the board (console command I2C), then turn the stream back on.
"""
from __future__ import annotations

import subprocess
import sys
import time
from pathlib import Path

import serial

TOOLS = Path(__file__).resolve().parents[1]


class Link:
    def __init__(self, port: str):
        self.port = port
        self.ser = None
        self.t_try = 0.0
        self.lost = ""        # why the port is closed, "" while open
        self.i2c = ""         # last answer of the board's I2C command
        self.open()

    def open(self) -> bool:
        self.t_try = time.monotonic()
        try:
            ser = serial.Serial(None, 115200, timeout=0)
            ser.port = self.port
            ser.dtr = False
            ser.rts = False
            ser.open()
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.lost = str(e)
            return False
        self.ser = ser
        self.lost = ""
        return True

    def close(self, stop_stream: bool = True):
        if self.ser is None:
            return
        try:
            if stop_stream:
                self.ser.write(b"MIMIC 0\n")
                self.ser.flush()
            self.ser.close()
        except (serial.SerialException, OSError):
            pass
        self.ser = None

    def read(self) -> bytes:
        if self.ser is None:
            if time.monotonic() - self.t_try > 1.0:
                self.open()
            return b""
        try:
            return self.ser.read(16384)
        except (serial.SerialException, OSError) as e:
            self.lost = str(e)
            self.close(stop_stream=False)
            return b""

    def write(self, data: bytes):
        if self.ser is None:
            return
        try:
            self.ser.write(data)
        except (serial.SerialException, OSError) as e:
            self.lost = str(e)
            self.close(stop_stream=False)

    def restart(self) -> bool:
        """Reopen the port, recover + scan the I2C bus, stream again. The scan's answer lands in self.i2c."""
        self.close()
        time.sleep(0.2)
        self.i2c = "đang kiểm tra…"
        if not self.open():
            return False
        self.write(b"MIMIC 0\nI2C\nMIMIC 1\n")
        return True

    def note_line(self, ln: str) -> bool:
        """Keep the board's answer to I2C. True if the line was one."""
        if ln.startswith("I2C lines:"):
            self.i2c = ln[len("I2C lines:"):].strip()
            return True
        if ln.startswith("I2C 0x") or ln.startswith("I2C NONE"):
            self.i2c = (self.i2c + " → " if self.i2c and "→" not in self.i2c else "") + ln
            return True
        return False

    def status(self) -> str:
        if self.ser is None:
            return f"Mất cổng {self.port} (đang thử mở lại mỗi giây): {self.lost}"
        return ""


def switch_to(script: str, port: str, widget):
    """Close this window's port and open another master tool on the same port."""
    widget.link.close()
    subprocess.Popen([sys.executable, str(TOOLS / script), port])
    widget.close()
