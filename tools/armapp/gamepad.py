"""Game controllers (ctypes, no extra package), whether or not the window has focus:
  Xbox  through Windows XInput (USB, Bluetooth, wireless adapter)
  PS4   DualShock 4, read straight from its HID reports (it does not speak XInput)
An Xbox pad always wins when both are plugged in. PS4 buttons act as the Xbox button in the same
place: cross = A, circle = B, square = X, triangle = Y, L1/R1 = LB/RB, L2/R2 = LT/RT,
SHARE = View, OPTIONS = Menu."""
from __future__ import annotations

import ctypes
import math
import re
import threading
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
    name: str = ""                             # which pad: "Xbox" / "PS4"


@dataclass
class Raw:
    """One reading before dead zones: buttons as BUTTONS bits, sticks -1..1 (+y = up), triggers 0..255."""
    buttons: int = 0
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    lt: int = 0
    rt: int = 0


# Microsoft's recommended XInput dead zones (left 7849, right 8689 of 32767; triggers 30 of 255):
# a worn stick resting slightly off centre must never creep the arm.
DEAD_LEFT, DEAD_RIGHT, DEAD_TRIGGER = 7849 / 32767, 8689 / 32767, 30


def _stick(fx: float, fy: float, dead: float):
    """Radial dead zone, rescaled so the response starts at 0 just outside it."""
    m = math.hypot(fx, fy)
    if m < dead:
        return 0.0, 0.0
    k = min(1.0, (m - dead) / (1 - dead)) / m
    return fx * k, fy * k


class XInputPad:
    name = "Xbox"

    def __init__(self):
        self.dll = _load()
        self.index: int | None = None

    def poll(self) -> Raw | None:
        if self.dll is None:
            return None
        st = _State()
        for i in range(4) if self.index is None else (self.index,):
            if self.dll.XInputGetState(i, ctypes.byref(st)) == 0:
                self.index = i
                g = st.Gamepad
                return Raw(g.wButtons, g.sThumbLX / 32767.0, g.sThumbLY / 32767.0, g.sThumbRX / 32767.0,
                           g.sThumbRY / 32767.0, g.bLeftTrigger, g.bRightTrigger)
        self.index = None
        return None


# ---- PS4 (DualShock 4) ----

_HAT = [("up",), ("up", "right"), ("right",), ("right", "down"), ("down",), ("down", "left"), ("left",),
        ("left", "up")]
_DS4_FACE = {0x10: "x", 0x20: "a", 0x40: "b", 0x80: "y"}  # square, cross, circle, triangle
_DS4_MORE = {0x01: "lb", 0x02: "rb", 0x10: "back", 0x20: "start", 0x40: "ls", 0x80: "rs"}
_DS4_PATH = re.compile(r"054c.*(05c4|09cc|0ba0)")  # Sony; DualShock 4 v1, v2, USB wireless adapter
DS4_STALE_S = 0.5  # the pad reports all the time; silent this long = gone


def decode_ds4(r: bytes) -> Raw | None:
    """Report 0x01 (USB, short Bluetooth) or 0x11 (full Bluetooth: same data 2 bytes further)."""
    if len(r) >= 10 and r[0] == 0x01:
        d = r[1:10]
    elif len(r) >= 12 and r[0] == 0x11:
        d = r[3:12]
    else:
        return None
    names = list(_HAT[d[4] & 0x0F]) if d[4] & 0x0F < 8 else []
    names += [n for bit, n in _DS4_FACE.items() if d[4] & bit]
    names += [n for bit, n in _DS4_MORE.items() if d[5] & bit]

    def axis(v):  # 0..255, rest at 128
        return max(-1.0, min(1.0, (v - 128) / 127.0))

    lx, ly, rx, ry = (axis(v) for v in d[:4])
    return Raw(sum(BUTTONS[n] for n in names), lx, -ly + 0.0, rx, -ry + 0.0, d[7], d[8])


class _Guid(ctypes.Structure):
    _fields_ = [("a", wintypes.DWORD), ("b", wintypes.WORD), ("c", wintypes.WORD), ("d", ctypes.c_ubyte * 8)]


class _Iface(ctypes.Structure):
    _fields_ = [("cbSize", wintypes.DWORD), ("guid", _Guid), ("flags", wintypes.DWORD),
                ("reserved", ctypes.c_void_p)]


def _hid_paths() -> list[str]:
    """Device paths of all HID devices plugged in now."""
    setup, hid = ctypes.WinDLL("setupapi"), ctypes.WinDLL("hid")
    ptr, dword = ctypes.c_void_p, wintypes.DWORD
    setup.SetupDiGetClassDevsW.restype = ptr
    setup.SetupDiGetClassDevsW.argtypes = [ptr, wintypes.LPCWSTR, wintypes.HWND, dword]
    setup.SetupDiEnumDeviceInterfaces.argtypes = [ptr, ptr, ptr, dword, ptr]
    setup.SetupDiGetDeviceInterfaceDetailW.argtypes = [ptr, ptr, ptr, dword, ptr, ptr]
    setup.SetupDiDestroyDeviceInfoList.argtypes = [ptr]
    guid = _Guid()
    hid.HidD_GetHidGuid(ctypes.byref(guid))
    devs = setup.SetupDiGetClassDevsW(ctypes.byref(guid), None, None, 0x12)  # present + interfaces
    out, i = [], 0
    try:
        while True:
            it = _Iface()
            it.cbSize = ctypes.sizeof(it)
            if not setup.SetupDiEnumDeviceInterfaces(devs, None, ctypes.byref(guid), i, ctypes.byref(it)):
                return out
            i += 1
            buf = ctypes.create_string_buffer(2048)
            # size of the fixed part of the detail struct, as Windows wants it (64 / 32 bit)
            ctypes.cast(buf, ctypes.POINTER(dword))[0] = 8 if ctypes.sizeof(ptr) == 8 else 6
            if setup.SetupDiGetDeviceInterfaceDetailW(devs, ctypes.byref(it), buf, len(buf), None, None):
                out.append(ctypes.wstring_at(ctypes.addressof(buf) + 4))
    finally:
        setup.SetupDiDestroyDeviceInfoList(devs)


class Ds4Pad:
    """A background thread finds the pad, reads its reports and keeps only the newest one."""
    name = "PS4"

    def __init__(self, clock=time.monotonic, start=True):
        self.clock = clock
        self.last: tuple[float, Raw] | None = None
        if start:
            threading.Thread(target=self._run, daemon=True, name="ds4").start()

    def on_report(self, r: bytes):
        raw = decode_ds4(r)
        if raw is not None:
            self.last = (self.clock(), raw)

    def poll(self) -> Raw | None:
        last = self.last
        return last[1] if last is not None and self.clock() - last[0] < DS4_STALE_S else None

    def _run(self):
        while True:
            try:
                for path in _hid_paths():
                    if _DS4_PATH.search(path.lower()):
                        self._read_all(path)
            except OSError:
                pass
            self.last = None
            time.sleep(1.0)

    def _read_all(self, path):
        """Read reports until the pad is unplugged."""
        k32, hid = ctypes.WinDLL("kernel32"), ctypes.WinDLL("hid")
        k32.CreateFileW.restype = ctypes.c_void_p
        k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
                                    wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p]
        k32.ReadFile.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p, ctypes.c_void_p]
        k32.CloseHandle.argtypes = [ctypes.c_void_p]
        hid.HidD_GetFeature.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.ULONG]
        h = k32.CreateFileW(path, 0x80000000, 3, None, 3, 0, None)  # read only, shared
        if h in (None, ctypes.c_void_p(-1).value):
            return
        try:
            feat = ctypes.create_string_buffer(64)
            feat[0] = 0x02  # reading this one makes a Bluetooth pad send full reports all the time
            hid.HidD_GetFeature(h, feat, len(feat))
            size = 547 if "054c_pid" in path.lower() else 64  # report length: Bluetooth / USB
            buf, n = ctypes.create_string_buffer(size), wintypes.DWORD()
            while k32.ReadFile(h, buf, size, ctypes.byref(n), None):
                self.on_report(buf.raw[:n.value])
        finally:
            k32.CloseHandle(h)


class Gamepad:
    """Call read() at the control rate. Pads are listed best first; one that is not in use is looked
    for only once a second (XInputGetState on an empty slot is slow). When the pad in use goes away,
    read() first reports "not connected", so the app stops the arm before another pad takes over."""

    def __init__(self, pads=None, clock=time.monotonic):
        self.pads = [XInputPad(), Ds4Pad()] if pads is None else pads
        self.clock = clock
        self.active = None
        self.last_scan = -1e9
        self.prev = 0

    def read(self) -> PadState:
        now = self.clock()
        raw = None
        if self.active is not None:
            raw = self.active.poll()
            if raw is None:
                self.active = None
                self.last_scan = now
                return PadState()
        if self.active is not self.pads[0] and now - self.last_scan >= 1.0:
            self.last_scan = now
            better = self.pads if self.active is None else self.pads[:self.pads.index(self.active)]
            for p in better:
                got = p.poll()
                if got is not None:
                    self.active, raw = p, got
                    self.prev = got.buttons  # buttons held while plugging in don't fire
                    break
        if raw is None:
            return PadState()
        lx, ly = _stick(raw.lx, raw.ly, DEAD_LEFT)
        rx, ry = _stick(raw.rx, raw.ry, DEAD_RIGHT)
        w = raw.buttons
        held = {n for n, bit in BUTTONS.items() if w & bit}
        pressed = {n for n, bit in BUTTONS.items() if w & bit and not self.prev & bit}
        self.prev = w
        trig = lambda v: max(0.0, (v - DEAD_TRIGGER) / (255.0 - DEAD_TRIGGER))  # noqa: E731
        return PadState(True, lx, ly, rx, ry, trig(raw.lt), trig(raw.rt), held, pressed, self.active.name)


def expo(v: float, k: float = 0.6) -> float:
    """Soft centre for fine moves, full speed at the end: mix of linear and cubic."""
    return (1 - k) * v + k * v * v * v
