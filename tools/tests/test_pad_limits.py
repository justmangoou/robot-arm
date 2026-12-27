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

    def __init__(self, pose, carry):
        self.p, self.t = list(pose), list(pose)
        self.v, self.ff, self.age = [0.0] * 3, [0.0] * 3, 9
        lim = [m.SERVO_LIMITS[n] for n in k.ARM]
        self.top, self.acc = [a * carry for a, _ in lim], [b * carry for _, b in lim]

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
        fw = Ramp(start, m.CARRY_ARM if carry else 1.0)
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
                    self.w.pad_j5_beat = 0.0
                    lim = (top * 0.9, acc * 0.9) if carry else (top, acc)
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

    def test_dpad_turns_only_j5(self):
        def send(*moves):
            self.assertIsNotNone(self.place(165, 90, False))
            return [c for _, new in self.drive([0] * 3, moves, False) for c in new]

        with mock.patch.object(self.w, "_pad_trim_step") as trim, mock.patch.object(self.w, "go_safe") as safe:
            for b in ("left", "right"):  # thumb slips onto "up" and lets go of the side first
                got = send((0.1, dict(held={b}, pressed={b})), (0.1, dict(held={b, "up"}, pressed={"up"})),
                           (0.1, dict(held={"up"}, pressed=set())), (0.4, {}))
                self.assertTrue(got and all(c.startswith("JS * * *") for c in got), got)
            self.assertTrue(all(c.args[0] == 0 and not c.args[1] for c in trim.call_args_list))
            safe.assert_not_called()
            trim.reset_mock()
            send((0.02, dict(held={"up"}, pressed={"up"})), (0.1, {}))  # alone it still works
            self.assertEqual(trim.call_args_list[0].args[:2], (1, True))
            both = {"lb", "rb"}
            self.assertEqual(send((0.02, dict(held=both | {"right"}, pressed={"right"})), (0.1, {})), [])
            safe.assert_called_once()
            self.assertIn("H", send((0.02, dict(held=both | {"left"}, pressed={"left"})), (0.1, {})))
            self.w.at_home = False

    def j5(self, *moves, carry=True):
        """Every J5 angle sent, one list entry per tick (None: nothing sent)."""
        self.assertIsNotNone(self.place(165, 90, carry))
        self.w.pad_j5_beat = 0.0
        out = []
        for _, new in self.drive([0] * 3, moves, carry):
            got = [c.split()[4] for c in new if c.startswith("JS * * *")]
            out.append(tuple(map(float, got[-1].split(":"))) if got else None)
        return out

    def test_j5_turns_in_beats_while_sucking(self):
        for b, way in (("right", 1), ("left", -1)):
            tap = [x for x in self.j5((0.02, dict(held={b})), (0.8, {})) if x]
            self.assertEqual(tap[-1], (90.0 + 3 * way, 0.0))  # one tap = exactly one beat
            ticks = self.j5((3.0, dict(held={b})), (0.6, {}))
            sent = [x for x in ticks if x]
            stops = [p for p, v in sent if v == 0]
            self.assertAlmostEqual(abs(stops[-1] - 90), 36, delta=4)  # 12 deg/s on average
            self.assertTrue(all(abs(abs(p2 - p1) - 3) < 0.02 for p1, p2 in zip(stops, stops[1:])), stops)
            self.assertLess(max(abs(v) for _, v in sent), 35)
            self.assertGreater(ticks[:150].count(None), 10)  # rests between beats
            fine = [x for x in self.j5((0.02, dict(held={b}, lt=1.0)), (0.6, {})) if x]
            self.assertEqual(fine[-1], (90.0 + way, 0.0))
        free = [x for x in self.j5((1.0, dict(held={"right"})), (0.5, {}), carry=False) if x]
        self.assertGreater(free[-1][0], 145)  # without suction: as fast as before

    def test_j5_when_suction_changes_in_mid_turn(self):
        for first in (False, True):
            self.place(165, 90, first)
            self.w.pad_j5_beat = 0.0
            sent = []
            for i, (_, new) in enumerate(self.drive([0] * 3, ((1.0, dict(held={"right"})), (0.6, {})), first)):
                if i == 15:
                    self.w.carrying = not first
                sent += [tuple(map(float, c.split()[4].split(":"))) for c in new if c.startswith("JS * * *")]
            self.assertTrue(all(b[0] >= a[0] for a, b in zip(sent, sent[1:])), sent)
            self.assertLess(max(abs(b[1] - a[1]) for a, b in zip(sent, sent[1:])), 15, sent)  # no jump in speed
            self.assertEqual(sent[-1][1], 0)

    def test_auto_run_turns_j5_in_beats_while_sucking(self):
        from armapp import autopick as ap
        w = self.w
        for carry in (False, True):
            self.place(165, 90, carry)
            a = next(x for x in vars(w).values() if hasattr(x, "j5_goal") and hasattr(x, "actions"))
            a.timer = w.lift_timer = QTimer()
            a.path, a.until, a.base_ready = [], 0.0, 0.0
            a.actions = [("j5", 80.0), ("waitbase",), ("msg", "done")]
            start, n = type(self).now, len(w.link.cmds)
            last = None
            with mock.patch.object(ap.time, "monotonic", lambda: type(self).now):
                while a.timer is not None and type(self).now < start + 20:
                    type(self).now += ap.TICK
                    had = len(w.link.cmds)
                    a._tick()
                    if len(w.link.cmds) > had:
                        last = type(self).now
            w.lift_timer = None
            sent = [float(c.split()[1]) for c in w.link.cmds[n:] if c.startswith("S3 ")]
            self.assertEqual(sent, [87.0, 84.0, 81.0, 80.0] if carry else [80.0])
            self.assertGreater(type(self).now - last, 0.2)  # it waited for the last beat


if __name__ == "__main__":
    unittest.main()
