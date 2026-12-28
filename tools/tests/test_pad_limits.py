"""The pad on the whole app, against a board that runs the firmware's own ramp, on a pretend clock:
into every limit and back, with suction off and on. The board must keep up with what the app sends
(27/12: the elbow hit the reach limit at full speed and pulled the arm back towards the base), and
after a stop the app must start again from the pose it really sent (the wrist swung at every start)."""
import copy
import os
import sys
import unittest
from pathlib import Path
from unittest import mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QObject, QTimer, Signal  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from armapp import gamepad as gp, kinematics as k, main_window as m, settings as cfg  # noqa: E402

LIM = [(45.6, 180), (7, 180), (21.5, 90), (0, 180)]
NAMES = ("shoulder", "elbow", "wrist", "gripper")


class Board(QObject):
    line = Signal(str)
    port = Signal(str, str)

    def __init__(self, name=None):
        super().__init__()
        self.cmds = []

    def send(self, q):
        self.cmds.append(q)
        return True

    def close(self):
        pass


class Ramp:
    """ServoJoints::ramp(), streaming branch (src/servo_joints.cpp)."""

    def __init__(self, pose):
        self.p, self.t = list(pose), list(pose)
        self.v, self.ff, self.age = [0.0] * 3, [0.0] * 3, 9
        lim = [m.SERVO_LIMITS[n] for n in k.ARM]
        self.top, self.acc = [a for a, _ in lim], [b for _, b in lim]

    def tick(self, cmds):
        self.age += 1
        for c in cmds:
            if c.startswith("JS"):
                self.age = 0
                for i, x in enumerate(c.split()[1:4]):
                    if x != "*":
                        d, _, v = x.partition(":")
                        self.t[i] = float(d)
                        self.ff[i] = max(-self.top[i], min(self.top[i], float(v or 0)))
        for i in range(3):
            ff = self.ff[i] if self.age <= 4 else 0.0
            d = self.t[i] - self.p[i]
            want = max(-self.top[i], min(self.top[i], ff + d / 0.1))
            dv = self.acc[i] * 0.02
            self.v[i] += max(-dv, min(dv, want - self.v[i]))
            n = self.p[i] + self.v[i] * 0.02
            if ff == 0 and (n - self.t[i]) * d > 0:
                n, self.v[i] = self.t[i], 0.0
            self.p[i] = n


class PadLimits(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        store = copy.deepcopy(cfg.DEFAULTS)
        store["upright"].update(shoulder=134.2, elbow=41.2, wrist=55.1)  # the real arm, 27/12
        cls.patches = [mock.patch.object(cfg, "load", lambda: copy.deepcopy(store)),
                       mock.patch.object(cfg, "save", lambda d: None), mock.patch.object(m, "Link", Board)]
        for p in cls.patches:
            p.start()
        cls.w = w = m.MainWindow("COM_TEST")
        for t in w.findChildren(QTimer):
            t.stop()
        w.link.port.emit("COM_TEST", "")
        for i, n in enumerate(NAMES):
            w.link.line.emit(f"  S{i} <deg>   {n} {LIM[i][0]} to {LIM[i][1]}")
        cls.app.processEvents()
        w.pad_on.setChecked(True)
        cls.now = 1000.0
        cls.state = gp.PadState(True)
        w.pad_source = lambda: cls.state

    @classmethod
    def tearDownClass(cls):
        for p in cls.patches:
            p.stop()

    def place(self, x, z, carry):
        w = self.w
        w.pad_arm = None
        for i, n in enumerate(NAMES):
            w.link.line.emit(f"S{i} {n} 90.0  (GPIO{i}, {LIM[i][0]} to {LIM[i][1]})")
        r = list(w.ranges())
        r[1] = (max(r[1][0], m.MIN_BEND), r[1][1])
        q = k.ik_exact((x, z), 180, 1, r)
        if q is None:
            return None
        s = w.cal.servos(q)
        for i, n in enumerate(k.ARM):
            w.link.line.emit(f"S{i} {n} {s[i]:.2f}  (GPIO{i}, {LIM[i][0]} to {LIM[i][1]})")
        w.carrying = carry
        return w.cal.servos(w.pose())

    def drive(self, start, moves, carry):
        """Yields (board, new commands) every 20 ms tick."""
        cls, w = type(self), self.w
        fw = Ramp(start)
        with mock.patch.object(m.time, "monotonic", lambda: cls.now):
            w.pad_t = cls.now
            for sec, stick in moves:
                cls.state = gp.PadState(True, **stick)
                for _ in range(round(sec / 0.02)):
                    cls.now += 0.02
                    n = len(w.link.cmds)
                    w._pad_tick()
                    new = w.link.cmds[n:]
                    fw.tick(new)
                    yield fw, new

    def test_board_keeps_up_at_every_limit(self):
        up, down, out, back = dict(ly=1.0), dict(ly=-1.0), dict(lx=1.0), dict(lx=-1.0)
        cases = 0
        for carry in (False, True):
            for x, z in ((100, 100), (165, 60), (190, 80), (190, 110)):
                for there, home in ((up, down), (down, up), (out, back), (back, out)):
                    start = self.place(x, z, carry)
                    if start is None:
                        continue
                    cases += 1
                    worst = 0.0
                    for fw, _ in self.drive(start, ((1.6, there), (0.5, {}), (0.8, home), (0.5, {})), carry):
                        worst = max(worst, *(abs(a - b) for a, b in zip(fw.t, fw.p)))
                    self.assertLess(worst, 2.0, f"carry={carry} from ({x}, {z}) push {there}: {worst:.1f} deg behind")
        self.assertGreaterEqual(cases, 20)

    def test_starts_again_from_the_pose_it_stopped_at(self):
        start = self.place(165, 90, True)
        self.assertIsNotNone(start)
        for fw, _ in self.drive(start, ((0.6, dict(ly=-1.0)), (0.6, {})), True):
            pass
        stopped = list(fw.t)
        self.assertLess(max(abs(a - b) for a, b in zip(self.w.cal.servos(self.w.pose()), stopped)), 0.02)
        for _, new in self.drive(stopped, ((0.06, dict(ly=1.0)),), True):
            for c in new:
                if c.startswith("JS"):
                    wrist = float(c.split()[3].split(":")[0])
                    self.assertLess(abs(wrist - stopped[2]), 0.3)

    def test_j5_never_turns_back_after_letting_go(self):
        top, acc = m.SERVO_LIMITS["gripper"]
        for carry in (False, True):
            for btn, way in (("rb", 1), ("lb", -1), ("right", 1), ("left", -1)):
                for hold in (0.06, 0.2, 0.5, 1.0, 2.5):  # the longest one runs into the limit
                    self.assertIsNotNone(self.place(165, 90, carry))
                    lim = (top * m.CARRY_J5, acc) if carry else (top, acc)
                    pos = tgt = 90.0
                    vel = ff = 0.0
                    path = [pos]
                    for _, new in self.drive([0] * 3, ((hold, dict(held={btn})), (0.8, {})), carry):
                        for c in new:
                            if c.startswith("JS * * *"):
                                tgt, ff = map(float, c.split()[4].split(":"))
                        want = max(-lim[0], min(lim[0], ff + (tgt - pos) / 0.1))
                        vel += max(-lim[1] * 0.02, min(lim[1] * 0.02, want - vel))
                        n = pos + vel * 0.02
                        if ff == 0 and (n - tgt) * (tgt - pos) > 0:
                            n, vel = tgt, 0.0
                        pos = n
                        path.append(pos)
                    back = max(((a - b) * way for a, b in zip(path, path[1:])), default=0)
                    msg = f"carry={carry} {btn} {hold} s: ends {path[-1]:.1f}, furthest {max(p * way for p in path) * way:.1f}"
                    self.assertGreater((path[-1] - 90) * way, 1.0, msg)
                    self.assertLess(back, 0.05, msg)
                    self.assertLess((max(p * way for p in path) - path[-1] * way), 0.1, msg)
                    released = path[round(hold / 0.02)]
                    self.assertLess(abs(path[-1] - released), 9.0, msg)

    def test_suction_slows_only_j5(self):
        def cmds(carry, **stick):
            for _ in self.drive([0] * 3, ((0.5, {}),), carry):  # finish what the last case left moving
                pass
            self.assertIsNotNone(self.place(165, 90, carry))
            return [c for _, new in self.drive([0] * 3, ((0.8, stick), (0.5, {})), carry) for c in new]
        def top(cs):
            return max(abs(float(c.split(":")[1])) for c in cs if c.startswith("JS * * *"))
        for stick in (dict(lx=1.0), dict(ly=1.0), dict(held={"x"}), dict(held={"y"})):
            self.assertEqual(cmds(False, **stick), cmds(True, **stick), stick)
        full = self.w.s["pad"]["j5_speed"]
        self.assertAlmostEqual(top(cmds(False, held={"right"})), full, delta=0.2)
        self.assertAlmostEqual(top(cmds(True, held={"right"})), full * m.CARRY_J5, delta=0.2)
        for carry in (False, True):  # LT: its own slow speed, the same with and without a part
            self.assertAlmostEqual(top(cmds(carry, held={"right"}, lt=1.0)), m.PAD_SLOW["j5"], delta=0.2)

    def test_dpad_turns_only_j5(self):
        def send(*moves):
            self.assertIsNotNone(self.place(165, 90, False))
            return [c for _, new in self.drive([0] * 3, moves, False) for c in new]

        with mock.patch.object(self.w, "go_safe") as safe:
            for b in ("left", "right"):  # thumb slips onto "up" and lets go of the side first
                got = send((0.2, dict(held={b}, pressed={b})), (0.1, dict(held={b, "up"}, pressed={"up"})),
                           (0.1, dict(held={"up"}, pressed=set())), (0.4, {}))
                self.assertTrue(got and all(c.startswith("JS * * *") for c in got), got)
            safe.assert_not_called()
            both = {"lb", "rb"}
            self.assertEqual(send((0.02, dict(held=both | {"right"}, pressed={"right"})), (0.1, {})), [])
            safe.assert_called_once()
            self.assertIn("H", send((0.02, dict(held=both | {"left"}, pressed={"left"})), (0.1, {})))
            self.w.at_home = False

    # ---- D-pad up / down: J4 alone; both stick clicks: parallel again ----

    def go(self, *moves, start=True, x=165, z=90):
        if start:
            self.w.pad_free = False
            for _ in self.drive([0] * 3, ((0.5, {}),), False):
                pass
            self.assertIsNotNone(self.place(x, z, False))
        return [c for _, new in self.drive([0] * 3, moves, False) for c in new]

    def test_dpad_up_down_turns_only_j4_and_stays(self):
        w = self.w
        for b, way in (("up", 1), ("down", -1)):
            self.go((0.02, {}))
            tip0, s0 = k.chain(*w.pose())[3], w.cal.servos(w.pose())
            got = self.go((0.5, dict(held={b})), (0.6, {}), start=False)
            self.assertTrue(got and all(c.startswith("JS * * ") and len(c.split()) == 4 for c in got), got)
            self.assertTrue(got[-1].endswith(":0"))
            q = w.pose()
            self.assertGreater((k.chain(*q)[3][0] - tip0[0]) * way, 10.0)  # up = away from the base
            self.assertAlmostEqual(w.cal.servos(q)[0], s0[0], delta=0.02)
            self.assertTrue(w.pad_free)
            self.assertIn("J4", w.par_btn.text())
            lean = k.tool_dir(q)
            self.assertGreater(abs(lean - 180), 8)
            for stick in (dict(lx=0.6), dict(ly=0.6), dict(lx=-0.6)):  # the arm moves on with that angle
                self.assertTrue(self.go((0.3, stick), (0.4, {}), start=False))
                self.assertAlmostEqual(k.tool_dir(w.pose()), lean, delta=0.2)

    def test_diagonal_press_turns_j4_not_j5(self):
        for b in ("up", "down"):
            for side in ("left", "right"):
                both = dict(held={b, side})
                for moves in (((0.5, both), (0.6, {})),                                   # together
                              ((0.1, dict(held={b})), (0.4, both), (0.1, dict(held={side})), (0.6, {}))):
                    got = self.go(*moves)
                    self.assertTrue(got and all(len(c.split()) == 4 for c in got), (b, side, got))
                got = self.go((0.06, dict(held={side})), (0.5, both), (0.6, {}))  # side first by a moment
                self.assertGreater(sum(len(c.split()) == 4 for c in got), 20)
                j5 = [float(c.split()[4].split(":")[0]) for c in got if len(c.split()) == 5]
                self.assertLess(max(j5) - min(j5), 2.0)
                got = self.go((0.3, dict(held={side})), (0.4, both), (0.6, {}))  # J5 running: a late slip
                self.assertTrue(all(len(c.split()) == 5 for c in got), got)

    def test_j4_never_turns_back(self):
        top, acc = m.SERVO_LIMITS["wrist"]
        for b in ("up", "down"):
            for hold in (0.06, 0.3, 1.0, 4.0):
                self.go((0.02, {}))
                s0 = pos = tgt = self.w.cal.servos(self.w.pose())[2]
                vel = ff = 0.0
                path = [pos]
                for _, new in self.drive([0] * 3, ((hold, dict(held={b})), (0.8, {})), False):
                    for c in new:
                        tgt, ff = map(float, c.split()[3].split(":"))
                    want = max(-top, min(top, ff + (tgt - pos) / 0.1))
                    vel += max(-acc * 0.02, min(acc * 0.02, want - vel))
                    n = pos + vel * 0.02
                    if ff == 0 and (n - tgt) * (tgt - pos) > 0:
                        n, vel = tgt, 0.0
                    pos = n
                    path.append(pos)
                    self.assertGreaterEqual(k.chain(*self.w.pose())[3][1], self.w.z_band()[0] - 0.5)
                way = 1 if path[-1] > s0 else -1
                back = max((a - c) * way for a, c in zip(path, path[1:]))
                self.assertLess(back, 0.05, (b, hold))

    def test_both_clicks_back_to_parallel(self):
        w = self.w
        for b in ("up", "down"):
            self.go((0.6, dict(held={b})), (0.5, {}))
            tip = k.chain(*w.pose())[3]
            with mock.patch.object(w, "go_height") as h:
                got = self.go((0.06, dict(held={"ls"}, pressed={"ls"})), (0.1, dict(held={"ls", "rs"})),
                              (0.06, dict(held={"rs"})), (4.0, {}), start=False)
                h.assert_not_called()
            self.assertFalse(w.pad_free or w.pad_realign)
            self.assertAlmostEqual(k.tool_dir(w.pose()), 180, delta=0.1)
            self.assertLess(max(abs(a - c) for a, c in zip(tip, k.chain(*w.pose())[3])), 1.0, b)
            self.assertTrue(got)
            self.assertEqual(self.go((0.5, {}), start=False), [])  # and then it is quiet
            self.assertIn("SONG SONG", w.par_btn.text())
            self.go((0.3, dict(lx=-0.6)), (0.4, {}), start=False)
            self.assertAlmostEqual(k.tool_dir(w.pose()), 180, delta=0.1)

    def test_one_click_is_still_a_height(self):
        for b, slot in (("ls", 1), ("rs", 2)):
            with mock.patch.object(self.w, "go_height") as h:
                self.go((0.1, dict(held={b}, pressed={b})), (0.1, {}))
                h.assert_called_once_with(slot)


if __name__ == "__main__":
    unittest.main()
