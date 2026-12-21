"""Filter for the master arm's pot readings (raw ADS1115 counts, 50 per second).

Measured on the real master arm (19/12): standing still, every pot moves only ~10 counts
(~0.1 deg), but the cheap WH148 wipers give single-sample jumps of hundreds of counts, and a hand
on the arm adds small shakes. So, per channel:
  1. median of the last MEDIAN samples: drops single jumps (a lone spike never reaches the arm)
  2. exponential smoothing, time constant SMOOTH_S: takes out the small shake
  3. hysteresis HOLD_DEG: the output only moves once the smoothed value is more than this away,
     then follows it at that distance. Standing still, the output does not change at all, so
     the big arm does not twitch. Costs HOLD_DEG of lag when the direction reverses.
"""
from __future__ import annotations

import math
from collections import deque

COUNTS_FULL = 26400       # 3.3 V at the ADS1115's +-4.096 V range
POT_DEG = 300.0           # WH148 electrical travel, end to end
COUNTS_PER_DEG = COUNTS_FULL / POT_DEG  # ~88
MEDIAN = 5                # samples (5 at 50 Hz = 100 ms window, 40 ms delay)
SMOOTH_S = 0.08           # s
HOLD_DEG = 0.5            # deg


class PotFilter:
    """One channel. feed(count, t) -> filtered count (float), or None until the first sample."""

    def __init__(self, median=MEDIAN, smooth_s=SMOOTH_S, hold_deg=HOLD_DEG):
        self.win = deque(maxlen=median)
        self.smooth_s = smooth_s
        self.hold = hold_deg * COUNTS_PER_DEG
        self.ema = None
        self.out = None
        self.t = None

    def reset(self):
        self.win.clear()
        self.ema = self.out = self.t = None

    def feed(self, count, t):
        if count is None or count < 0:  # channel failed this time: keep the last output
            return self.out
        self.win.append(count)
        med = sorted(self.win)[len(self.win) // 2]
        if self.ema is None:
            self.ema = self.out = float(med)
        else:
            dt = max(0.0, t - self.t)
            self.ema += (med - self.ema) * (1 - math.exp(-dt / self.smooth_s))
            if self.ema > self.out + self.hold:
                self.out = self.ema - self.hold
            elif self.ema < self.out - self.hold:
                self.out = self.ema + self.hold
        self.t = t
        return self.out


class MasterFilter:
    """All pot channels of one "A" line."""

    def __init__(self, n=5, **kw):
        self.ch = [PotFilter(**kw) for _ in range(n)]

    def reset(self):
        for f in self.ch:
            f.reset()

    def feed(self, counts, t):
        return [f.feed(c, t) for f, c in zip(self.ch, counts)]


# ---------- which ADS input is which joint ----------
# The firmware sends the 7 inputs of the two ADS1115 in this fixed order (include/config.h,
# kMasterChannels). If the master's wires are plugged into other inputs, settings.json
# "master"."channel_map" says which input feeds each role (found by tools/master_pins.py), so
# nothing has to be re-flashed.
ADS_INPUTS = ["0x4A A3", "0x4A A2", "0x4A A1", "0x4A A0", "0x49 A3", "0x49 A2", "0x49 A1"]
ROLES = ["J1", "J2", "J3", "J4", "J5", "công tắc", "vref"]
DEFAULT_MAP = list(range(7))


def channel_map(settings: dict) -> list[int]:
    """The saved map, or the default one if it is missing or broken."""
    m = (settings.get("master") or {}).get("channel_map")
    if isinstance(m, list) and sorted(m) == DEFAULT_MAP:
        return [int(i) for i in m]
    return list(DEFAULT_MAP)


def apply_map(vals: list[int], cmap: list[int]) -> list[int]:
    """Raw "A" line values (firmware order) -> values in role order J1..J5, switch, vref."""
    return [vals[i] for i in cmap]


def explain_bus(line: str) -> str | None:
    """Board message about the master's I2C bus -> what it means, in Vietnamese; None if not one."""
    if not line.startswith("I2C bus STILL STUCK"):
        return None
    if "SCL LOW" in line:
        return ("Dây SCL (GPIO7) đang bị kéo về 0 V: có thứ gì đó nối SCL xuống GND (dây chiết áp / GND cắm nhầm "
                "vào SCL, hoặc dây bị kẹp, chạm khi xoay). Board tự nối lại khi hết chạm.")
    if "SDA LOW" in line:
        return ("Dây SDA (GPIO6) đang bị kéo về 0 V: có thứ gì đó nối SDA xuống GND, hoặc một ADS bị treo. "
                "Board tự nối lại khi hết chạm.")
    return "Bus I2C bị kẹt. Board tự thử nối lại mỗi giây."
