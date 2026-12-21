"""Test one freshly soldered master-arm pot (or the suction switch) at a time. Used by master_pottest.py.

A pot test has three phases, all on the raw readings (50 per second, no filter, so faults show):
  STILL1  hands off for STILL_S: peak-to-peak and spikes. A good WH148 moves ~10 counts (0.1 deg).
  SWEEP   turn the joint slowly end to end and back: span, jumps of the median-of-3 reading (a dead
          or dirty spot on the track), raw spikes, whether it reaches 0 V / 3.3 V, and whether pots
          that already passed move too (wires touching).
  STILL2  hands off again: a wiper that only makes contact in some positions shows here.
The switch test: flip it SWITCH_FLIPS times; it must go cleanly between ~0 V and ~3.3 V.

Verdicts: ĐẠT, ĐẠT_LƯU_Ý (works, but read the notes), HỎNG (redo the solder / replace the part).
"""
from __future__ import annotations

import statistics

from .master_filter import COUNTS_PER_DEG

FULL = 26400
RAIL = 0.01 * FULL            # within 1 % of 0 V / 3.3 V
STILL_S = 4.0                 # first still phase
STILL2_S = 3.0
P2P_GOOD = 0.5                # deg peak-to-peak standing still (median-of-3)
P2P_BAD = 1.5
SPIKE_DEG = 2.0               # raw sample that jumps this far and comes straight back
JUMP_DEG = 5.0                # median-of-3 step while turning slowly (50 Hz: 250 deg/s)
MIN_SPAN = 40.0               # deg the joint must be turned in SWEEP
SWEEP_STILL_S = 1.5           # SWEEP ends by itself once the joint stood still this long after MIN_SPAN
SWEEP_MAX_S = 40.0
CROSS_DEG = 4.0               # another (already passed) pot moving this much while this one turns
SW_HIGH = 2.8 / 3.3 * FULL
SW_LOW = 0.5 / 3.3 * FULL
SWITCH_FLIPS = 4              # changes (on->off or off->on) needed
SWITCH_MAX_S = 30.0

IDLE, STILL1, SWEEP, STILL2, SWITCH, DONE = "idle", "still1", "sweep", "still2", "switch", "done"
PASS, NOTE, FAIL = "ĐẠT", "ĐẠT_LƯU_Ý", "HỎNG"
VERDICT_TEXT = {PASS: "ĐẠT", NOTE: "ĐẠT (có lưu ý)", FAIL: "HỎNG"}
VERDICT_COLOR = {PASS: "#3fb950", NOTE: "#f0b429", FAIL: "#ff7b72", None: "#6e7681"}


def deg(c):
    return c / COUNTS_PER_DEG


def med3(vals):
    return [statistics.median(vals[max(0, i - 1):i + 2]) for i in range(len(vals))]


def spikes(vals):
    """Single samples that jump > SPIKE_DEG away and straight back."""
    sp = SPIKE_DEG * COUNTS_PER_DEG
    d = [b - a for a, b in zip(vals, vals[1:])]
    return sum(1 for a, b in zip(d, d[1:]) if abs(a) > sp and abs(b) > sp and a * b < 0)


def still_report(vals, name):
    """(problems, notes, metrics) for a hands-off phase."""
    bad, note = [], []
    if len(vals) < 20:
        return [f"{name}: quá ít số đo ({len(vals)}): mất kết nối?"], [], {}
    m = med3(vals)
    p2p = deg(max(m) - min(m))
    sk = spikes(vals)
    mean = statistics.mean(vals)
    met = {"p2p": p2p, "spikes": sk, "volt": mean / FULL * 3.3}
    if all(v <= RAIL for v in m) or all(v >= FULL - RAIL for v in m):
        at = "0 V" if mean <= RAIL else "3,3 V"
        bad.append(f"{name}: đứng ở {at}. Nếu khớp không ở cuối hành trình: chân GIỮA chạm "
                   f"{'GND' if at == '0 V' else '3V3'}, hoặc chiết áp mất dây {'3V3' if at == '0 V' else 'GND'}")
    if p2p > P2P_BAD:
        bad.append(f"{name}: rung {p2p:.1f}° khi để yên (tốt: ≤ {P2P_GOOD}°): chân giữa hàn kém / lỏng, hoặc chiết áp hỏng")
    elif p2p > P2P_GOOD:
        note.append(f"{name}: rung {p2p:.1f}° khi để yên (tốt: ≤ {P2P_GOOD}°): hơi nhiễu, xem lại mối hàn")
    if sk >= 2:
        bad.append(f"{name}: {sk} gai khi để yên: con trượt mất tiếp xúc")
    elif sk == 1:
        note.append(f"{name}: 1 gai khi để yên")
    return bad, note, met


class PotTest:
    def __init__(self):
        self.reset(None, set())

    def reset(self, role, others):
        """role: 0..4 = J1..J5, 5 = switch. others: roles that already passed (checked for crosstalk)."""
        self.role = role
        self.others = set(others) - {role}
        self.phase = IDLE
        self.t0 = 0.0
        self.vals = {STILL1: [], SWEEP: [], STILL2: [], SWITCH: []}
        self.times = []                  # SWEEP sample times
        self.other_lo = {}
        self.other_hi = {}
        self.flips = 0
        self.sw_state = None
        self.mid_run = 0
        self.mid_long = 0                # times the switch sat between on and off for > 0.2 s
        self.verdict = None
        self.problems, self.notes = [], []
        self.metrics = {}

    def start(self, role, others, now):
        self.reset(role, others)
        self.phase = SWITCH if role == 5 else STILL1
        self.t0 = now

    def finish_sweep(self, now):
        if self.phase == SWEEP:
            self.phase, self.t0 = STILL2, now

    @property
    def running(self):
        return self.phase not in (IDLE, DONE)

    def elapsed(self, now):
        return now - self.t0

    def sweep_span(self):
        v = self.vals[SWEEP]
        if len(v) < 3:
            return 0.0
        m = med3(v)
        return deg(max(m) - min(m))

    def feed(self, row, now):
        """row: 7 raw values in role order (J1..J5, switch, vref); negative = read error."""
        if not self.running:
            return
        v = row[self.role]
        if v is None or v < 0:
            return
        if self.phase == SWITCH:
            self.vals[SWITCH].append(v)
            st = 1 if v >= SW_HIGH else 0 if v <= SW_LOW else None
            if st is None:
                self.mid_run += 1
                if self.mid_run == 10:   # 0.2 s
                    self.mid_long += 1
            else:
                self.mid_run = 0
                if self.sw_state is not None and st != self.sw_state:
                    self.flips += 1
                self.sw_state = st
            return
        self.vals[self.phase].append(v)
        if self.phase == SWEEP:
            self.times.append(now)
            for o in self.others:
                ov = row[o]
                if ov is None or ov < 0:
                    continue
                self.other_lo[o] = min(self.other_lo.get(o, ov), ov)
                self.other_hi[o] = max(self.other_hi.get(o, ov), ov)

    def tick(self, now):
        """Advance the phase by time. Returns True when the test just finished."""
        e = now - self.t0
        if self.phase == STILL1 and e >= STILL_S:
            self.phase, self.t0 = SWEEP, now
        elif self.phase == SWEEP:
            if self.sweep_span() >= MIN_SPAN and self.stood_still(now):
                self.finish_sweep(now)
            elif e > SWEEP_MAX_S:
                self.finish_sweep(now)
        elif self.phase == STILL2 and e >= STILL2_S:
            self.judge()
            return True
        elif self.phase == SWITCH and (self.flips >= SWITCH_FLIPS or e > SWITCH_MAX_S):
            self.judge()
            return True
        return False

    def stood_still(self, now):
        v, t = self.vals[SWEEP], self.times
        recent = [x for x, tt in zip(v, t) if now - tt < SWEEP_STILL_S]
        if len(recent) < SWEEP_STILL_S * 40 or now - t[0] < SWEEP_STILL_S + 1:
            return False
        m = med3(recent)
        return deg(max(m) - min(m)) < 1.0

    def judge(self):
        self.phase = DONE
        bad, note, met = [], [], {}
        if self.role == 5:
            v = self.vals[SWITCH]
            met = {"flips": self.flips, "mid": self.mid_long}
            if not v:
                bad.append("không có số đo: mất kết nối?")
            elif self.flips == 0:
                lo, hi = min(v) / FULL * 3.3, max(v) / FULL * 3.3
                bad.append(f"không thấy công tắc đổi (đo {lo:.2f}–{hi:.2f} V). Cần: bật ≈ 3,3 V, tắt ≈ 0 V. "
                           "Xem dây công tắc, điện trở kéo xuống")
            elif self.flips < SWITCH_FLIPS:
                note.append(f"chỉ thấy {self.flips} lần đổi (cần {SWITCH_FLIPS})")
            if self.mid_long:
                bad.append(f"{self.mid_long} lần đứng lưng chừng (0,5–2,8 V) quá 0,2 s: tiếp xúc kém / thiếu điện trở kéo")
        else:
            b, n, m1 = still_report(self.vals[STILL1], "Để yên lần 1")
            bad += b
            note += n
            met["p2p1"] = m1.get("p2p")
            met["spikes1"] = m1.get("spikes")
            met["volt"] = m1.get("volt")
            sv = self.vals[SWEEP]
            span = self.sweep_span()
            met["span"] = span
            if span < MIN_SPAN:
                bad.append(f"Xoay: chỉ thấy đổi {span:.0f}° (cần ≥ {MIN_SPAN:.0f}°). Đang xoay mà số không đổi: "
                           "chân GIỮA chưa nối vào ADS, hoặc chiết áp thiếu 3V3/GND")
            if len(sv) > 3:
                m = med3(sv)
                jumps = sum(1 for a, b in zip(m, m[1:]) if abs(b - a) > JUMP_DEG * COUNTS_PER_DEG)
                sk = spikes(sv)
                met["jumps"], met["spikes_sweep"] = jumps, sk
                if jumps >= 2:
                    bad.append(f"Xoay: {jumps} lần nhảy cóc > {JUMP_DEG:.0f}°: đoạn ray bẩn / mòn / chết. Xoay chậm "
                               "thử lại; vẫn vậy thì thay chiết áp")
                elif jumps == 1:
                    note.append("Xoay: 1 lần nhảy cóc (có thể do xoay quá nhanh)")
                if sk >= 6:
                    bad.append(f"Xoay: {sk} gai: con trượt mất tiếp xúc khi chạy")
                elif sk >= 2:
                    note.append(f"Xoay: {sk} gai (WH148 rẻ hay có, bộ lọc xử lý được)")
                if span >= MIN_SPAN and (min(m) <= RAIL or max(m) >= FULL - RAIL):
                    note.append("Xoay: chạm đầu 0 V / 3,3 V: khi lắp trục, chỉnh để tư thế home nằm giữa hành trình")
            for o in sorted(self.others):
                if o in self.other_lo:
                    mv = deg(self.other_hi[o] - self.other_lo[o])
                    if mv > CROSS_DEG:
                        note.append(f"J{o + 1} (đã đạt) cũng đổi {mv:.0f}° khi xoay khớp này. Không chạm J{o + 1} mà "
                                    "vẫn vậy: hai dây đang chạm nhau / chung chân")
            b, n, m2 = still_report(self.vals[STILL2], "Để yên lần 2")
            bad += b
            note += n
            met["p2p2"] = m2.get("p2p")
        self.problems, self.notes, self.metrics = bad, note, met
        self.verdict = FAIL if bad else NOTE if note else PASS
