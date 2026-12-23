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
# Base (J1) only, stronger: its pot wanders slowly (23/12, standing still: 1 s means move ~1.6 deg,
# raw max-min 2.8 deg). Smoothing cannot take out a slow wander, only the hold can: with these, 14 s
# of that recording gave no output change at all. Costs up to BASE_HOLD_DEG of lag on a reversal.
BASE_MEDIAN = 9           # samples (180 ms window)
BASE_SMOOTH_S = 0.3       # s
BASE_HOLD_DEG = 2.0       # deg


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
        # channel 0 = base (J1): its own, stronger filter unless the caller sets one for all
        self.ch = [PotFilter(**kw) for _ in range(n)]
        if not kw and n > 0:
            self.ch[0] = PotFilter(median=BASE_MEDIAN, smooth_s=BASE_SMOOTH_S, hold_deg=BASE_HOLD_DEG)

    def reset(self):
        for f in self.ch:
            f.reset()

    def feed(self, counts, t):
        return [f.feed(c, t) for f, c in zip(self.ch, counts)]


# ---------- base pot, ratiometric (firmware: J1 = wiper - pot GND, vref = pot GND - pot 3V3) ----------
SPAN_OK = (20000, 30000)  # counts: -vref in this band = the sense wires are there (~3.3 V = 26400)
SPAN_SMOOTH_S = 0.5       # s: the span changes slowly; smoothing it keeps its noise out of J1


class BaseRatio:
    """J1 := J1 * COUNTS_FULL / span, so the base reads its position on the pot (0..COUNTS_FULL)
    whatever the GND and 3V3 at the pot do. Values outside SPAN_OK (sense wires not there yet, old
    wiring): J1 passes through unchanged."""

    def __init__(self):
        self.span = None
        self.t = None

    def reset(self):
        self.span = self.t = None

    def apply(self, vals: list[int], t: float) -> list[int]:
        """vals in role order (J1..J5, switch, vref); returns a copy with J1 corrected."""
        span = -vals[6] if vals[6] != -1 else None
        if span is None or not SPAN_OK[0] <= span <= SPAN_OK[1]:
            return vals
        if self.span is None:
            self.span = float(span)
        else:
            self.span += (span - self.span) * (1 - math.exp(-max(0.0, t - self.t) / SPAN_SMOOTH_S))
        self.t = t
        out = list(vals)
        if vals[0] >= 0:
            out[0] = round(vals[0] * COUNTS_FULL / self.span)
        return out


# ---------- which ADS input is which joint ----------
# The firmware sends the 7 inputs of the two ADS1115 in this fixed order (include/config.h,
# kMasterChannels). If the master's wires are plugged into other inputs, settings.json
# "master"."channel_map" says which input feeds each role (found by tools/master_pins.py), so
# nothing has to be re-flashed.
ADS_INPUTS = ["0x48 A3", "0x48 A2", "0x48 A1", "0x48 A0", "0x49 A3", "0x49 A2", "0x49 A1"]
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


# ---------- pots -> joint angles ----------
# Home calibration (settings.json "master", taken in tools/master_sim.py): with the master in its
# home pose, its pots read home_counts and it stands for the angles home_deg =
# [base deg, shoulder/elbow/wrist tilts, J5 servo deg]. Each joint then = home + sign * turn.
VOLT = 4.096 / 32768      # volts per count (ADS1115, +-4.096 V range)
SWITCH_ON_V = 2.0         # switch above this = suck
SWITCH_OFF_V = 1.0        # below this = release; in between: keep the last state


def master_deg(counts, home_counts, home_deg, sign) -> tuple[list[float], list[float]]:
    """Filtered counts J1..J5 -> (angles like home_deg, turn since home in deg per joint)."""
    turned = [sign[i] * (counts[i] - home_counts[i]) / COUNTS_PER_DEG for i in range(5)]
    return [home_deg[i] + turned[i] for i in range(5)], turned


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
