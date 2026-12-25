"""CleanPots: the close-following filter used by the pot tools."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from armapp.master_filter import COUNTS_PER_DEG as D, CleanPots  # noqa: E402


def feed(c, rows, t0=0.0):
    out = None
    for i, r in enumerate(rows):
        out = c.feed(r, t0 + i * 0.02)
    return out


class CleanPotsTest(unittest.TestCase):
    def test_small_shake_gives_no_movement(self):
        c = CleanPots()
        feed(c, [[10000] * 5] * 50)
        outs = {tuple(c.feed([10000 + (20 if i % 2 else -20)] * 5, 1 + i * 0.02)) for i in range(100)}
        self.assertEqual(len(outs), 1)

    def test_noise_is_flagged_but_never_freezes_the_joint(self):
        # turning at 60 deg/s with a 6 deg spike every 5th sample: the output keeps up all the way
        c = CleanPots()
        feed(c, [[10000] * 5] * 50)
        for i in range(50):
            true = 10000 + i * 1.2 * D
            out = c.feed([10000, 10000, round(true + (6 * D if i % 5 == 0 else 0)), 10000, 10000], 1 + i * 0.02)
            if i > 10:
                self.assertAlmostEqual(out[2], true, delta=4.5 * D)
        self.assertEqual(c.noisy, [False, False, True, False, False])

    def test_lone_spike_never_shows(self):
        c = CleanPots()
        feed(c, [[10000] * 5] * 50)
        outs = [c.feed([10000 + (3000 if i == 5 else 0)] * 5, 1 + i * 0.02)[0] for i in range(20)]
        self.assertEqual(set(outs), {10000.0})

    def test_little_lag_while_turning(self):
        c = CleanPots()
        feed(c, [[10000] * 5] * 50)
        for i in range(50):  # 60 deg/s
            out = c.feed([round(10000 + i * 1.2 * D)] * 5, 1 + i * 0.02)
        self.assertLess((10000 + 49 * 1.2 * D - out[0]) / D / 60, 0.045)  # s behind the raw trace

    def test_back_and_forth_noise_averages_out_then_follows(self):
        c = CleanPots()
        before = feed(c, [[10000] * 5] * 50)
        burst = [[10000, 10000, 10000 + (900 if i % 2 else -900), 10000, 10000] for i in range(20)]
        during = feed(c, burst, 1.0)
        self.assertAlmostEqual(during[2], before[2], delta=4 * D)
        self.assertTrue(c.noisy[2])
        after = feed(c, [[10000, 10000, 12000, 10000, 10000]] * 100, 1.4)
        self.assertFalse(c.noisy[2])
        self.assertAlmostEqual(after[2], 12000, delta=D)

    def test_follows_a_turn(self):
        c = CleanPots()
        ramp = [[round(10000 + min(60, i * 1.2) * D)] * 5 for i in range(80)]
        out = feed(c, ramp)
        for v in out:
            self.assertAlmostEqual(v, 10000 + 60 * D, delta=D)

    def test_grainy_pot_still_follows(self):
        # J3 on 25/12: ~0.3-0.5 deg of grain all the time; it must not be held for that
        c = CleanPots()
        grain = [0, 11, -8, 10, -12, 2, 8, -10]
        rows = [[round(10000 + min(60, max(0, i - 50) * 1.2) * D) + grain[i % 8]] * 5 for i in range(150)]
        out = feed(c, rows)
        self.assertFalse(any(c.noisy))
        self.assertAlmostEqual(out[2], 10000 + 60 * D, delta=1.5 * D)

    def test_failed_reading_is_ignored(self):
        c = CleanPots()
        feed(c, [[10000] * 5] * 20)
        self.assertEqual(c.feed([-1] * 5, 0.5), [10000] * 5)


if __name__ == "__main__":
    unittest.main()
