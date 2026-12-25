"""CleanPots: filter + noise gate, as used by the pot tools."""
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

    def test_noise_holds_only_that_joint_then_recovers(self):
        c = CleanPots()
        before = feed(c, [[10000] * 5] * 50)
        burst = [[10000, 10000, 10000 + (900 if i % 2 else -900), 10000, 10000] for i in range(20)]
        during = feed(c, burst, 1.0)
        self.assertEqual(during[2], before[2])
        self.assertEqual(c.noisy, [False, False, True, False, False])
        after = feed(c, [[10000, 10000, 12000, 10000, 10000]] * 100, 1.4)
        self.assertFalse(c.noisy[2])
        self.assertAlmostEqual(after[2], 12000, delta=D)

    def test_follows_a_turn(self):
        c = CleanPots()
        ramp = [[round(10000 + min(60, i * 1.2) * D)] * 5 for i in range(80)]
        out = feed(c, ramp)
        for v in out:
            self.assertAlmostEqual(v, 10000 + 60 * D, delta=D)

    def test_failed_reading_is_ignored(self):
        c = CleanPots()
        feed(c, [[10000] * 5] * 20)
        self.assertEqual(c.feed([-1] * 5, 0.5), [10000] * 5)


if __name__ == "__main__":
    unittest.main()
