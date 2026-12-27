"""Full angle calibration: a pretend arm with known errors must be found again."""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from armapp import calib_fit as f  # noqa: E402
from armapp import kinematics as k  # noqa: E402
from armapp.calib_meas import arm_poses  # noqa: E402

UP = {"shoulder": 130.6, "elbow": 45.7, "wrist": 47.3}
FLIP = {"shoulder": True, "wrist": True}
OLD = k.Calib(dict(UP), {}, FLIP, [[0.0, 12.0], [53.9, 9.7], [74.2, 8.4], [99.9, 12.8]])
TRUE = k.Calib({"shoulder": 135.0, "elbow": 50.0, "wrist": 61.0}, {}, FLIP, [],
               {"shoulder": 0.93, "elbow": 0.95, "wrist": 1.08})
LIM = {"shoulder": (45.6, 180), "elbow": (7, 180), "wrist": (21.5, 90)}


def rows(noise=0.0, height=True, j4_sign=1, seed=1):
    rnd = random.Random(seed)
    poses = arm_poses([OLD.tilt_range(n, *LIM[n]) for n in k.ARM], 50, 220)
    out = []
    for name, desc, q in poses:
        s = OLD.servos(q)
        e = f.expected(TRUE, s)
        out.append({"name": name, "kind": "arm", "servo": s, **{c: e[c] + rnd.gauss(0, noise) for c in ("up", "fore", "tool")},
                    "h": e["h"] if height else None})
    s = OLD.servos(poses[4][2])
    for i, d in enumerate((-16, -8, 0, 8, 16)):
        t = [s[0], s[1], s[2] + d]
        out.append({"name": f"J4-{i}", "kind": "j4", "servo": t, "tool": j4_sign * f.expected(TRUE, t)["tool"]})
    out.append({"name": "J4-back", "kind": "j4back", "servo": list(s), "tool": f.expected(TRUE, s)["tool"] + 1.5})
    return out


class FitTest(unittest.TestCase):
    def test_calib_scale_round_trip(self):
        q = [20.0, 60.0, -5.0]
        for a, b in zip(TRUE.tilts(TRUE.servos(q)), q):
            self.assertAlmostEqual(a, b, 6)
        self.assertAlmostEqual(TRUE.tilt("elbow", TRUE.servo_for("elbow", 33.0)), 33.0, 6)
        lo, hi = TRUE.tilt_range("shoulder", 45.6, 180)
        self.assertAlmostEqual(TRUE.servo_for("shoulder", hi), 45.6, 6)

    def test_poses(self):
        self.assertEqual(len(rows()), 15)

    def test_finds_the_errors(self):
        r = f.fit(OLD, rows())
        self.assertTrue(r.ok, r.msg)
        for n in k.ARM:
            self.assertAlmostEqual(r.scale[n], TRUE.scale[n], 1)
        self.assertLess(r.after["tip"], 1.0)
        self.assertLess(r.after["h"], 1.0)
        self.assertLess(r.after["tool"], 0.4)
        self.assertGreater(r.before["tip"], 8.0)
        self.assertAlmostEqual(r.play, 1.5, 2)
        self.assertEqual(r.redo, {})

    def test_line_is_vertical_and_tool_parallel_afterwards(self):
        r = f.fit(OLD, rows(noise=1.0))
        new = k.Calib(r.upright, {}, FLIP, r.wrist, r.scale)
        for cal, limit in ((OLD, None), (new, 4.0)):
            real = [TRUE.tilts(cal.servos(k.ik_exact((150, z), 180, 1))) for z in range(90, 170, 10)]
            x = [k.chain(*q)[2][0] for q in real]
            if limit:
                self.assertLess(max(x) - min(x), before)
                self.assertLess(max(abs(k.tool_dir(q) - 180) for q in real), 2.5)
            before = max(x) - min(x)

    def test_noise_does_not_bend_the_wrist(self):
        for seed in range(8):
            r = f.fit(OLD, rows(noise=1.0, seed=seed))
            self.assertIn(len(r.wrist), (0, 2))
            self.assertLess(r.after["tool"], 1.6)

    def test_real_slope_is_kept(self):
        data = rows()
        for r in data:
            if r["kind"] == "arm":
                r["tool"] += 0.15 * (f.real_tilts(r)[0] + f.real_tilts(r)[1] - 90)
        r = f.fit(OLD, data)
        self.assertEqual(len(r.wrist), 2)
        self.assertLess(r.after["tool"], 0.5)

    def test_too_little_data(self):
        self.assertFalse(f.fit(OLD, rows()[:3]).ok)
        no_tool = [{**r, "tool": None} for r in rows()]
        self.assertFalse(f.fit(OLD, no_tool).ok)

    def test_few_rows_change_only_the_offset(self):
        r = f.fit(OLD, rows()[2:7])
        self.assertEqual(r.scale["shoulder"], 1.0)

    def test_wrong_sign_is_caught(self):
        self.assertFalse(f.fit(OLD, rows(j4_sign=-1)).ok)
        bad = rows()
        bad[4]["fore"] = -bad[4]["fore"] - 25
        self.assertIn(bad[4]["name"], f.fit(OLD, bad).redo)

    def test_ruler_disagrees(self):
        bad = rows()
        for r in bad:
            if r["kind"] == "arm":
                r["h"] = f.expected(OLD, r["servo"])["h"]
        self.assertFalse(f.fit(OLD, bad).ok)

    def test_taught_point_stays_where_it_really_is(self):
        r = f.fit(OLD, rows())
        new = k.Calib(r.upright, {}, FLIP, r.wrist, r.scale)
        x, z = f.move_point(OLD, new, 180.0, 60.0)
        a = k.chain(*TRUE.tilts(OLD.servos(k.ik_exact((180, 60), 180, 1))))[2]
        b = k.chain(*TRUE.tilts(new.servos(k.ik_exact((x, z), 180, 1))))[2]
        self.assertLess(abs(a[0] - b[0]) + abs(a[1] - b[1]), 1.5)


if __name__ == "__main__":
    unittest.main()
