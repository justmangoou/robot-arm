"""MasterMode: which joints the master drives, and that nothing else is ever commanded."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from armapp import master_mode as mm  # noqa: E402

P = dict(lost_s=.3, start_wait_s=1., settle_s=.3, noisy_wait_s=3., home_tol=10., approach=20., arrive=.5, vel=.8, base_vel=.8,
         base_acc=240., base_send=.05, base_lead=.1, switch_s=.05, j1=False, j5=False, catch_up=60.,
         catch_s=1., jump_stop=40., base_catch_up=40.)
HOME = [10000, 9000, 8000, 7000, 6000]


class Win:
    connected, carrying = True, False

    def __init__(self):
        self.sent = []
        self.cal = NS(servos=lambda q: [90 + a for a in q])
        self.joints = {n: NS(deg=90., clamp=lambda d: d, cmd=lambda d: f"B {d}", dragging=False, pending=None,
                             preview=None) for n in mm.JOINTS}

    def arm_ready(self):
        return True

    def angle_of(self, n):
        return self.joints[n].deg

    def send(self, c):
        self.sent.append(c)


class UseTest(unittest.TestCase):
    def setUp(self):
        cfg = {"master": {"home_counts": HOME, "home_deg": [0, 0, 0, 0, 90], "sign": [1] * 5}}
        for target in ("load",):
            p = mock.patch.object(mm.cfg, target, return_value=cfg)
            p.start()
            self.addCleanup(p.stop)
        clock = mock.patch.object(mm.time, "monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.now = 100.0
        self.sw = 0  # suction switch at release
        self.win = Win()
        self.m = mm.MasterMode(self.win, P, {n: (200., 1000.) for n in mm.SERVOS}, .5, .5)

    def run_s(self, seconds, turn):
        for i in range(round(seconds / .02)):
            self.now += .02
            c = [round(h + d * 88) for h, d in zip(HOME, turn(i))]
            self.m.feed("A " + " ".join(map(str, c)) + f" {self.sw} 0", self.now)
            self.m.tick(self.now)

    def test_worn_base_pot_does_not_stop_the_arm_when_left_out(self):
        self.m.enter()
        self.run_s(1, lambda i: [0] * 5)
        self.assertEqual(self.m.state, "follow")
        self.run_s(3, lambda i: [40 if i % 2 else -40, min(20, i * .4), 0, 0, 0])
        self.assertIsNone(self.m.hold)
        self.assertAlmostEqual(self.win.joints["shoulder"].deg, 110, delta=1)
        self.assertFalse([c for c in self.win.sent if c.startswith("B ")])

    def test_noisy_base_pot_stops_only_the_base_then_it_catches_up_slowly(self):
        self.m.use_joint("base", True)
        self.m.enter()
        self.run_s(6, lambda i: [0] * 5)
        self.assertEqual(self.m.state, "follow")
        base0 = self.m.c["base"]
        self.run_s(2, lambda i: [40 if i % 2 else -40, min(20, i * .4), 0, 0, 0])
        self.assertIsNone(self.m.hold)
        self.assertAlmostEqual(self.m.c["base"], base0, delta=3)
        self.assertAlmostEqual(self.win.joints["shoulder"].deg, 110, delta=1)
        # clean again, master's base now 30 deg away
        top = 0
        for _ in range(200):
            self.run_s(.02, lambda i: [30, 20, 0, 0, 0])
            top = max(top, abs(self.m.v["base"]))
        self.assertLessEqual(top, 40.01)
        self.assertAlmostEqual(self.m.c["base"], 30, delta=2.5)
        self.assertFalse(self.m.base_catch_up and abs(self.m.target["base"] - self.m.c["base"]) < 1)

    def test_noisy_shoulder_pot_still_stops_the_whole_arm(self):
        self.m.use_joint("base", True)
        self.m.enter()
        self.run_s(6, lambda i: [0] * 5)
        self.run_s(2, lambda i: [20, 40 if i % 2 else -40, 20, 0, 0])
        self.assertIsNotNone(self.m.hold)
        self.assertEqual((self.m.v["base"], self.m.v["elbow"]), (0, 0))
        self.assertLess(self.win.joints["elbow"].deg, 95)

    def test_spike_bursts_on_the_shoulder_never_throw_the_arm_off(self):
        self.m.enter()
        self.run_s(1.5, lambda i: [0] * 5)
        burst = [0, 0, 16, 17, 0, 15, 0, 0, 18, 0, 16, 0]  # deg off, as seen on J2 at +21 deg
        # it may wait for a moment, but must not run after the spikes, and must end up in the right place
        off = 0
        for i in range(150):
            true = min(45, i * .6)
            self.run_s(.02, lambda _: [0, true + (burst[i % 12] if 20 < i < 70 else 0), 0, 0, 0])
            off = max(off, self.win.joints["shoulder"].deg - 90 - true)
        self.assertLess(off, 6)
        self.assertAlmostEqual(self.win.joints["shoulder"].deg, 135, delta=1)
        self.assertEqual(self.m.state, "follow")

    def test_reading_that_jumps_and_stays_stops_following(self):
        # loose 3V3 wire: J4 reads another angle from one sample to the next
        for jump in (50, 90, -70):
            with self.subTest(jump=jump):
                self.setUp()
                self.m.enter()
                self.run_s(1.5, lambda i: [0] * 5)
                before = self.win.joints["wrist"].deg
                self.run_s(3, lambda i: [0, 0, 0, jump, 0])
                self.assertEqual(self.m.state, "idle")
                self.assertTrue(self.m.bad)
                self.assertAlmostEqual(self.win.joints["wrist"].deg, before, delta=6)

    def test_fast_hand_is_followed_without_a_stop(self):
        import math
        self.m.enter()
        self.run_s(1.5, lambda i: [0] * 5)
        for i in range(200):  # 35 deg swings, up to 180 deg/s
            a = 35 * math.sin(i * .02 * 5.1)
            self.run_s(.02, lambda _: [0, a, a, a, 0])
            self.assertIsNone(self.m.hold)
        self.assertEqual(self.m.state, "follow")

    def test_switch_no_signal_means_release(self):
        self.m.enter()
        self.run_s(1.5, lambda i: [0] * 5)
        self.win.sent.clear()
        self.sw = 26409
        self.run_s(.5, lambda i: [0] * 5)
        self.assertEqual([c for c in self.win.sent if c[0] == "U"], ["U1"])
        self.sw = -2  # 0 V often reads a hair below zero: still a release
        self.run_s(.5, lambda i: [0] * 5)
        self.assertEqual([c for c in self.win.sent if c[0] == "U"], ["U1", "U0"])

    def test_does_not_start_with_the_switch_at_suck(self):
        self.sw = 26400
        self.m.enter()
        self.run_s(1.5, lambda i: [0] * 5)
        self.assertEqual(self.m.state, "idle")
        self.assertFalse([c for c in self.win.sent if c[0] == "U" or c.startswith("JS")])

    def test_noisy_pot_at_start_gives_up_with_a_message(self):
        self.m.enter()
        self.run_s(5, lambda i: [0, 40 if i % 2 else -40, 0, 0, 0])
        self.assertEqual(self.m.state, "idle")
        self.assertTrue(self.m.bad)
        self.assertFalse([c for c in self.win.sent if c.startswith(("JS", "B "))])

    def test_base_can_be_switched_on_but_not_while_following(self):
        self.assertTrue(self.m.use_joint("base", True))
        self.assertIn("base", self.m.use)
        self.m.enter()
        self.run_s(6, lambda i: [0] * 5)
        self.assertEqual(self.m.state, "follow")
        self.assertFalse(self.m.use_joint("base", False))
        self.assertIn("base", self.m.use)
        self.assertTrue([c for c in self.win.sent if c.startswith("B ")])


if __name__ == "__main__":
    unittest.main()
