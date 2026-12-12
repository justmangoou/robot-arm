"""Xbox controller through Windows XInput (ctypes, no extra package). Works for USB,
Bluetooth and wireless-adapter pads, whether or not the window has focus."""
from __future__ import annotations

import ctypes
import math
import time
from ctypes import wintypes
from dataclasses import dataclass, field

BUTTONS = {
    "up": 0x0001, "down": 0x0002, "left": 0x0004, "right": 0x0008,
    "start": 0x0010, "back": 0x0020, "ls": 0x0040, "rs": 0x0080,
    "lb": 0x0100, "rb": 0x0200, "a": 0x1000, "b": 0x2000, "x": 0x4000, "y": 0x8000,
}


class _Gamepad(ctypes.Structure):
    _fields_ = [("wButtons", wintypes.WORD), ("bLeftTrigger", ctypes.c_ubyte),
                ("bRightTrigger", ctypes.c_ubyte), ("sThumbLX", ctypes.c_short),
                ("sThumbLY", ctypes.c_short), ("sThumbRX", ctypes.c_short),
                ("sThumbRY", ctypes.c_short)]


class _State(ctypes.Structure):
    _fields_ = [("dwPacketNumber", wintypes.DWORD), ("Gamepad", _Gamepad)]


def _load():
    for name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
        try:
            return getattr(ctypes.windll, name)
        except (OSError, AttributeError):
            continue
    return None


@dataclass
class PadState:
    connected: bool = False
    lx: float = 0.0  # sticks -1..1 after the dead zone, +y = up
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    lt: float = 0.0  # triggers 0..1
    rt: float = 0.0
    held: set = field(default_factory=set)     # buttons down now
    pressed: set = field(default_factory=set)  # buttons that went down since the last read


# Microsoft's recommended XInput dead zones (left 7849, right 8689 of 32767; triggers 30 of 255):
# a worn stick resting slightly off centre must never creep the arm.
DEAD_LEFT, DEAD_RIGHT, DEAD_TRIGGER = 7849 / 32767, 8689 / 32767, 30


def _stick(x: int, y: int, dead: float):
    """Radial dead zone, rescaled so the response starts at 0 just outside it."""
    fx, fy = x / 32767.0, y / 32767.0
    m = math.hypot(fx, fy)
    if m < dead:
        return 0.0, 0.0
    k = min(1.0, (m - dead) / (1 - dead)) / m
    return fx * k, fy * k


class Gamepad:
    """Call read() at the control rate. Disconnected slots are re-scanned only once a second,
    because XInputGetState on an empty slot is slow."""

    def __init__(self):
        self.dll = _load()
        self.index: int | None = None
        self.last_scan = 0.0
        self.prev = 0

    @property
    def available(self) -> bool:
        return self.dll is not None

    def _get(self, i: int):
        st = _State()
        return st if self.dll.XInputGetState(i, ctypes.byref(st)) == 0 else None

    def read(self) -> PadState:
        if self.dll is None:
            return PadState()
        st = None
        if self.index is not None:
            st = self._get(self.index)
            if st is None:
                self.index = None
                self.prev = 0
        if self.index is None:
            now = time.monotonic()
            if now - self.last_scan < 1.0:
                return PadState()
            self.last_scan = now
            for i in range(4):
                st = self._get(i)
                if st is not None:
                    self.index = i
                    self.prev = st.Gamepad.wButtons  # buttons held while plugging in don't fire
                    break
            if st is None:
                return PadState()
        g = st.Gamepad
        lx, ly = _stick(g.sThumbLX, g.sThumbLY, DEAD_LEFT)
        rx, ry = _stick(g.sThumbRX, g.sThumbRY, DEAD_RIGHT)
        w = g.wButtons
        held = {n for n, bit in BUTTONS.items() if w & bit}
        pressed = {n for n, bit in BUTTONS.items() if w & bit and not self.prev & bit}
        self.prev = w
        trig = lambda v: max(0.0, (v - DEAD_TRIGGER) / (255.0 - DEAD_TRIGGER))  # noqa: E731
        return PadState(True, lx, ly, rx, ry, trig(g.bLeftTrigger), trig(g.bRightTrigger), held, pressed)


def expo(v: float, k: float = 0.6) -> float:
    """Soft centre for fine moves, full speed at the end: mix of linear and cubic."""
    return (1 - k) * v + k * v * v * v
