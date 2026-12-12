"""Serial link to the board: finds the ESP32-C3 (USB VID 0x303A), reconnects by itself, and
hands every received line to the GUI thread through a Qt signal."""
from __future__ import annotations

import threading
import time

import serial
import serial.tools.list_ports
from PySide6.QtCore import QObject, Signal

ESPRESSIF_VID = 0x303A
BAUD = 115200


class Link(QObject):
    line = Signal(str)
    port = Signal(str, str)  # port name ("" = not connected), reason shown when not connected

    def __init__(self, port_name: str | None = None):
        super().__init__()
        self.port_name = port_name
        self.ser: serial.Serial | None = None
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _find(self):
        if self.port_name:
            return self.port_name
        for p in serial.tools.list_ports.comports():
            if p.vid == ESPRESSIF_VID:
                return p.device
        return None

    def _run(self):
        buf = b""
        last_reason = None
        while self.running:
            if self.ser is None:
                name = self._find()
                reason = ""
                if not name:
                    reason = "Đang tìm board… (cắm USB)"
                else:
                    try:
                        ser = serial.Serial(name, BAUD, timeout=0.05)
                        with self.lock:
                            self.ser = ser
                        buf = b""
                        last_reason = None
                        self.port.emit(name, "")
                        continue
                    except (serial.SerialException, OSError) as e:
                        busy = "denied" in str(e).lower() or "PermissionError" in repr(e)
                        reason = (f"{name} đang bị chương trình khác giữ (arm_bridge.py, Serial Monitor?)"
                                  if busy else f"Không mở được {name}")
                if reason != last_reason:
                    self.port.emit("", reason)
                    last_reason = reason
                time.sleep(1.0)
                continue
            try:
                chunk = self.ser.read(512)
            except (serial.SerialException, OSError):
                self._drop()
                continue
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                self.line.emit(raw.decode(errors="replace").rstrip("\r"))

    def _drop(self):
        with self.lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except (serial.SerialException, OSError):
                    pass
            self.ser = None
        self.port.emit("", "Mất kết nối, đang tìm lại…")

    def send(self, cmd: str) -> bool:
        with self.lock:
            ser = self.ser
            if ser is None:
                return False
            try:
                ser.write((cmd + "\n").encode())
                return True
            except (serial.SerialException, OSError):
                pass
        self._drop()
        return False

    def close(self):
        self.running = False
        with self.lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except (serial.SerialException, OSError):
                    pass
                self.ser = None
