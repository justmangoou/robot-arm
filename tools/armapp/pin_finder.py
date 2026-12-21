"""Find which ADS1115 input each master joint is wired to: the user turns one joint at a time, the
input that moves the most (clearly more than any other) gets that joint. No UI here: master_sim.py
shows it. (tools/master_pins.py is the stand-alone window doing the same.)
"""
from __future__ import annotations

import collections

from .master_filter import ADS_INPUTS, DEFAULT_MAP, ROLES

FULL = 26400                  # counts at 3.3 V
RAIL = 0.02 * FULL            # within 2 % of 0 V / 3.3 V = "at the end of the pot"
STEPS = [("J1", "Xoay ĐẾ (J1) qua lại vài lần, càng rộng càng tốt. Các khớp khác để yên."),
         ("J2", "Xoay VAI (J2) qua lại vài lần. Giữ yên khuỷu và cổ tay."),
         ("J3", "Xoay KHUỶU (J3) qua lại vài lần. Tay kia GIỮ CHẶT cổ tay để nó không xoay theo."),
         ("J4", "Xoay CỔ TAY (J4) qua lại vài lần."),
         ("J5", "Xoay ĐẦU XOAY (J5) qua lại vài lần."),
         ("công tắc", "Gạt CÔNG TẮC hút bật / tắt 3 lần.")]
MIN_MOVE = {"công tắc": 8000}  # counts the winning input must move
MIN_MOVE_POT = 1500            # ~17 deg
CLEAR = 3.0                    # winner must move this many times more than the runner-up
MIN_TIME = 2.0                 # s in a step before it can be accepted
NEXT_AFTER = 1.2               # s showing the result before the next step


class PinFinder:
    def __init__(self):
        self.win = [collections.deque(maxlen=3) for _ in range(7)]  # median of 3 drops lone spikes
        self.now_v = [None] * 7
        self.step = -1           # -1: idle; len(STEPS): finished
        self.found = {}          # role -> input index
        self.notes = {}          # role -> warning
        self.msg = ""
        self._reset_step(0.0)

    # ---------- control ----------

    def running(self):
        return 0 <= self.step < len(STEPS)

    def finished(self):
        return self.step >= len(STEPS)

    def start(self, now):
        self.found.clear()
        self.notes.clear()
        self.go(0, now)

    def go(self, n, now):
        self.step = n
        self._reset_step(now)
        self.msg = "Xong. Kiểm tra kết quả rồi bấm \"Lưu bảng chân\"." if self.finished() else \
            f"Bước {n + 1}/{len(STEPS)}: {STEPS[n][1]}"

    def redo(self, now):
        if self.finished():
            n = len(STEPS) - 1
        elif self.running():
            n = self.step
        else:
            return
        self.found.pop(STEPS[n][0], None)
        self.notes.pop(STEPS[n][0], None)
        self.go(n, now)

    def skip(self, now):
        if self.running():
            self.notes[STEPS[self.step][0]] = "bỏ qua"
            self.go(self.step + 1, now)

    def _reset_step(self, now):
        self.t_step = now
        self.t_done = None
        self.lo = [None] * 7
        self.hi = [None] * 7

    # ---------- data ----------

    def feed(self, raw, now):
        """raw: the 7 values of one "A" line, in firmware order (not mapped)."""
        for i, v in enumerate(raw[:7]):
            if v < 0:
                continue
            self.win[i].append(v)
            med = sorted(self.win[i])[len(self.win[i]) // 2]
            self.now_v[i] = med
            if self.running() and self.t_done is None:
                self.lo[i] = med if self.lo[i] is None else min(self.lo[i], med)
                self.hi[i] = med if self.hi[i] is None else max(self.hi[i], med)

    def span(self, i):
        return 0 if self.lo[i] is None else self.hi[i] - self.lo[i]

    def tick(self, now):
        """Call often: accepts a step when it is clear, moves on after a short pause."""
        if not self.running():
            return
        if self.t_done is not None:
            if now - self.t_done > NEXT_AFTER:
                self.go(self.step + 1, now)
            return
        role, text = STEPS[self.step]
        need = MIN_MOVE.get(role, MIN_MOVE_POT)
        used = set(self.found.values())
        moves = sorted(((self.span(i), i) for i in range(7) if i not in used), reverse=True)
        if not moves or now - self.t_step < MIN_TIME:
            return
        best, i = moves[0]
        second, j = moves[1] if len(moves) > 1 else (0, None)
        if best >= need and best >= CLEAR * max(second, 1):
            self.found[role] = i
            if role != "công tắc" and (self.lo[i] <= RAIL or self.hi[i] >= FULL - RAIL):
                self.notes[role] = "chạm đầu hành trình khi xoay: lắp lại trục cho home nằm giữa"
            self.t_done = now
            self.msg = f"{role} = {ADS_INPUTS[i]}  ✓  (để yên, sang bước sau…)"
        elif now - self.t_step > 10:
            if best < need:
                self.msg = (f"Bước {self.step + 1}: {text}\nChưa thấy đầu vào nào chạy đủ. Đang xoay mà không cột "
                            "nào chạy: chân GIỮA chiết áp chưa tới ADS, hoặc chiết áp không có 3V3/GND.")
            else:
                self.msg = (f"Bước {self.step + 1}: {text}\n2 đầu vào cùng chạy ({ADS_INPUTS[i]} "
                            f"{best / 88:.0f}°, {ADS_INPUTS[j]} {second / 88:.0f}°). Giữ yên các khớp khác rồi "
                            "bấm \"Làm lại bước\". Vẫn vậy: hai dây đang chạm nhau.")

    # ---------- result ----------

    def final_map(self):
        """7 input indexes in role order; roles not found take the left-over inputs in order."""
        left = [i for i in DEFAULT_MAP if i not in self.found.values()]
        return [self.found[r] if r in self.found else left.pop(0) for r in ROLES]

    def summary(self, cur_map):
        lines = []
        for role, _ in STEPS:
            r = ROLES.index(role)
            if role in self.found:
                s = f"{role} = {ADS_INPUTS[self.found[role]]}"
                if cur_map[r] != self.found[role]:
                    s += f" (trước: {ADS_INPUTS[cur_map[r]]})"
            else:
                s = f"{role} = ?"
            if role in self.notes:
                s += f"  ⚠ {self.notes[role]}"
            lines.append(s)
        return "\n".join(lines)
