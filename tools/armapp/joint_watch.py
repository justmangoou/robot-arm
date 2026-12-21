"""Per-joint health of the master arm, from the raw pot readings (50 per second): is this joint
being turned, is it noisy, is something wrong with its wiring. Used by master_sim.py.

Over the last WINDOW_S seconds, per joint:
  speed   how fast the (median-of-3) reading moves, deg/s: the joint is being turned
  spikes  single samples that jump > SPIKE_DEG and come straight back: the wiper lost contact
  rough   median of |second difference|, deg: smooth turning keeps it near 0 even when fast,
          a floating / badly soldered wiper makes it large even when nobody touches the arm
States, worst first: LỖI (no reading), HẾT TẦM (stuck at 0 V / 3.3 V), NHIỄU, ĐANG XOAY, ỔN.
"""
from __future__ import annotations

import statistics
from collections import deque

from .master_filter import COUNTS_PER_DEG

FULL = 26400
RAIL = 0.01 * FULL          # within 1 % of 0 V / 3.3 V: end of the pot, or a wire on 3V3/GND
WINDOW_S = 2.0
SPIKE_DEG = 2.0
SPIKES_NOISY = 3            # spikes in the window that count as noisy
ROUGH_NOISY = 0.3           # deg
MOVING = 8.0                # deg/s

OK, MOVE, NOISE, END, FAULT = "ỔN", "ĐANG XOAY", "NHIỄU", "HẾT TẦM", "LỖI"
COLORS = {OK: "#3fb950", MOVE: "#58a6ff", NOISE: "#f0b429", END: "#db6d28", FAULT: "#ff7b72", None: "#6e7681"}


class JointWatch:
    def __init__(self):
        self.hist = deque()    # (t, value or None)
        self.state = None
        self.why = ""
        self.speed = 0.0
        self.spikes = 0
        self.rough = 0.0
        self.value = None

    def feed(self, v, t):
        self.hist.append((t, None if v is None or v < 0 else v))
        while self.hist and t - self.hist[0][0] > WINDOW_S:
            self.hist.popleft()

    def update(self, now, alive):
        if not alive:
            self.state, self.why = None, "không có dữ liệu"
            return
        vals = [v for _, v in self.hist if v is not None]
        fails = sum(1 for _, v in self.hist if v is None)
        self.value = vals[-1] if vals else None
        if not vals or fails > len(self.hist) / 2:
            self.state, self.why = FAULT, "không đọc được kênh này (ADS không trả lời)"
            return
        d = [b - a for a, b in zip(vals, vals[1:])]
        sp = SPIKE_DEG * COUNTS_PER_DEG
        self.spikes = sum(1 for a, b in zip(d, d[1:]) if abs(a) > sp and abs(b) > sp and a * b < 0)
        dd = [abs(b - a) for a, b in zip(d, d[1:])]
        self.rough = statistics.median(dd) / COUNTS_PER_DEG if dd else 0.0
        med = [statistics.median(vals[max(0, i - 1):i + 2]) for i in range(len(vals))]
        span_t = self.hist[-1][0] - self.hist[0][0]
        recent = [m for (t, _), m in zip([h for h in self.hist if h[1] is not None], med) if now - t < 0.4]
        self.speed = (abs(recent[-1] - recent[0]) / COUNTS_PER_DEG / 0.4) if len(recent) > 2 and span_t > 0.4 else 0.0
        if all(m <= RAIL for m in med[-10:]) or all(m >= FULL - RAIL for m in med[-10:]):
            at = "0 V" if med[-1] <= RAIL else "3,3 V"
            self.state, self.why = END, (f"đứng ở {at}: chiết áp hết tầm (tay lớn sẽ không theo nữa). Không xoay mà vẫn vậy: "
                                         f"dây giữa chạm {'GND' if at == '0 V' else '3V3'} / đứt")
        elif self.spikes >= SPIKES_NOISY or self.rough > ROUGH_NOISY:
            parts = []
            if self.spikes >= SPIKES_NOISY:
                parts.append(f"{self.spikes} gai/2 s (con trượt mất tiếp xúc)")
            if self.rough > ROUGH_NOISY:
                parts.append(f"rung {self.rough:.1f}° (chân giữa lỏng / hàn kém)")
            self.state, self.why = NOISE, ", ".join(parts)
        elif self.speed > MOVING:
            self.state, self.why = MOVE, f"{self.speed:.0f}°/s"
        else:
            self.state, self.why = OK, "đứng yên, sạch"
