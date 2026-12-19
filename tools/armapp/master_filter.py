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
