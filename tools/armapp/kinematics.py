"""Arm geometry and inverse kinematics (side view: x forward, z up, mm).

Joint angles here are "tilts": degrees away from the upright pose, positive
leaning the arm forward (towards +x). Servo angles are converted with Calib.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

# ---- Geometry (from the 2D drawing) ----
H, L1, L2, L4 = 103.0, 115.0, 120.0, 114.5  # mm (L4: wrist axis to suction cup face, +11 mm longer gripper)
TOOL_OFFSET = 90.0  # in the upright pose the suction tool sticks out sideways
ARM = ("shoulder", "elbow", "wrist")

# Servo angles at which the arm points straight up with the tool square to it (= home).
DEFAULT_UPRIGHT = {"shoulder": 135.6, "elbow": 83.5, "wrist": 46.0, "gripper": 161.5}

rad = math.radians
deg = math.degrees


@dataclass
class Calib:
    """How servo angles map to tilts: upright angle, optional trim, and flipped direction."""

    upright: dict = field(default_factory=lambda: dict(DEFAULT_UPRIGHT))
    trim: dict = field(default_factory=dict)  # small corrections found by eye (wrist)
    flip: dict = field(default_factory=lambda: {"shoulder": True})
    # Wrist correction by pose: [[a1+a2, trim], ...] set by eye at a few poses (e.g. low and high).
    # Servo scale errors and play in the shoulder and elbow make the tool lean a little differently
    # as the arm moves, so one trim is not right everywhere. Interpolated on a1+a2 (the direction
    # of the forearm), constant beyond the ends. Empty: the single trim["wrist"] is used.
    wrist_pts: list = field(default_factory=list)
    # Servo degrees per real degree of the joint (missing = 1.0), measured by the full calibration
    # (calib_fit.py): hobby servos turn a few percent more or less than told.
    scale: dict = field(default_factory=dict)

    def gain(self, name: str) -> float:
        return self.scale.get(name, 1.0)

    def trim_at(self, a12: float | None) -> float:
        pts = self.wrist_pts
        if not pts:
            return self.trim.get("wrist", 0.0)
        if a12 is None:
            return sum(p[1] for p in pts) / len(pts)
        pts = sorted(pts)
        if a12 <= pts[0][0]:
            return pts[0][1]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if a12 <= x1:
                return y0 + (y1 - y0) * (a12 - x0) / (x1 - x0)
        return pts[-1][1]

    def ref(self, name: str, a12: float | None = None) -> float:
        t = self.trim_at(a12) if name == "wrist" else self.trim.get(name, 0.0)
        return self.upright.get(name, 0.0) + t

    def servos(self, q) -> list[float]:
        """Servo angles for arm tilts q (shoulder, elbow, wrist), with the pose's wrist trim."""
        a12 = q[0] + q[1]
        return [self.ref(n, a12 if n == "wrist" else None) + q[i] * self.sign(n) * self.gain(n) for i, n in enumerate(ARM)]

    def tilts(self, servo) -> list[float]:
        """Arm tilts from servo angles (shoulder, elbow, wrist): the inverse of servos()."""
        a1 = self.tilt("shoulder", servo[0])
        a2 = self.tilt("elbow", servo[1])
        return [a1, a2, (servo[2] - self.ref("wrist", a1 + a2)) * self.sign("wrist") / self.gain("wrist")]

    def sign(self, name: str) -> int:
        return -1 if self.flip.get(name) else 1

    def tilt(self, name: str, servo_deg: float) -> float:
        return (servo_deg - self.ref(name)) * self.sign(name) / self.gain(name)

    def servo_for(self, name: str, tilt: float) -> float:
        return self.ref(name) + tilt * self.sign(name) * self.gain(name)

    def tilt_range(self, name: str, lo: float, hi: float) -> tuple[float, float]:
        s = self.sign(name) / self.gain(name)
        a, b = (lo - self.ref(name)) * s, (hi - self.ref(name)) * s
        return (min(a, b), max(a, b))


def chain(a1: float, a2: float, a3: float) -> list[tuple[float, float]]:
    """Points [J2, J3, J4, tip] in mm for tilts a1..a3 in degrees."""
    pts = [(0.0, H)]
    ang = x = 0.0
    z = H
    for length, d in ((L1, a1), (L2, a2), (L4, a3 + TOOL_OFFSET)):
        ang += d
        x += length * math.sin(rad(ang))
        z += length * math.cos(rad(ang))
        pts.append((x, z))
    return pts


def tool_dir(q) -> float:
    """Tool direction: 0 = straight up, 90 = forward (+x), 180 = straight down."""
    return q[0] + q[1] + q[2] + TOOL_OFFSET


def _clamp(v, r):
    return max(r[0], min(r[1], v))


# ---- Damped least squares (used for J3/J4 handles and the "free" tool mode) ----


def solve_ik(goal, idx: int, phi, q0, ranges):
    """Iterative IK starting from q0, so motion stays continuous.

    idx: which point follows the goal: 1 = J3, 2 = J4, 3 = tool tip. Joints 0..idx-1 move.
    phi: wanted tool direction for idx 3 (soft), None = any. The first iterations pull gently
    towards upright so the arm stretches back out instead of staying folded.
    """
    q = list(q0)
    w_phi = 0.45 if idx == 3 and phi is not None else 0.0

    def resid(qq):
        p = chain(*qq)[idx]
        e = [goal[0] - p[0], goal[1] - p[1]]
        if w_phi:
            e.append(w_phi * (phi - tool_dir(qq)))
        return e

    LAMBDA, BIAS_ITERS, ITERS = 0.15, 80, 160
    for it in range(ITERS):
        e = resid(q)
        if it >= BIAS_ITERS and math.hypot(e[0], e[1]) < 0.2 and (len(e) < 3 or abs(e[2]) < 0.2):
            break
        J = np.zeros((len(e), idx))
        for c in range(idx):
            q2 = list(q)
            q2[c] += 0.01
            e2 = resid(q2)
            for r in range(len(e)):
                J[r, c] = (e[r] - e2[r]) / 0.01
        A = J @ J.T + (LAMBDA * LAMBDA) * np.eye(len(e))
        y = np.linalg.solve(A, np.array(e))
        dq_all = J.T @ y
        for c in range(idx):
            dq = max(-8.0, min(8.0, float(dq_all[c])))
            if it < BIAS_ITERS and idx == 3:
                dq -= 0.03 * q[c]
            q[c] = _clamp(q[c] + dq, ranges[c])
    e = resid(q)
    return q, math.hypot(e[0], e[1])


# ---- Fixed tool direction ----
#
# The wrist follows from shoulder, elbow and the allowed lean t: a3 = phi + t - 90 - a1 - a2.
# Cost per candidate, in mm:
#   tip distance to the goal + 1 per degree of lean + 8 per degree beyond the allowance
#   + 8 per mm the tip dips below the lowest height (or a joint below the floor)
#   + 0.05 per degree away from the current pose (of two equal answers, the nearer one wins).


def _cost(a1, a2, t, goal, phi, r3, floor, tol, cur, w_lean=1.0):
    a3 = _clamp(phi + t - TOOL_OFFSET - a1 - a2, r3)
    p = chain(a1, a2, a3)
    lean = abs(a1 + a2 + a3 + TOOL_OFFSET - phi)
    low = max(0.0, -p[1][1]) + max(0.0, -p[2][1]) + max(0.0, floor - p[3][1])
    return (math.hypot(goal[0] - p[3][0], goal[1] - p[3][1]) + w_lean * lean + 8 * max(0.0, lean - tol)
            + 8 * low + 0.05 * (abs(a1 - cur[0]) + abs(a2 - cur[1])))


def _cost_grid(A1, A2, T, goal, phi, r3, floor, tol, cur, w_lean=1.0):
    """_cost for numpy arrays (the coarse pass)."""
    a3 = np.clip(phi + T - TOOL_OFFSET - A1 - A2, r3[0], r3[1])
    t1 = np.radians(A1)
    t2 = np.radians(A1 + A2)
    t3 = np.radians(A1 + A2 + a3 + TOOL_OFFSET)
    p1x, p1z = L1 * np.sin(t1), H + L1 * np.cos(t1)
    p2x, p2z = p1x + L2 * np.sin(t2), p1z + L2 * np.cos(t2)
    tx, tz = p2x + L4 * np.sin(t3), p2z + L4 * np.cos(t3)
    lean = np.abs(A1 + A2 + a3 + TOOL_OFFSET - phi)
    low = np.maximum(0, -p1z) + np.maximum(0, -p2z) + np.maximum(0, floor - tz)
    return (np.hypot(goal[0] - tx, goal[1] - tz) + w_lean * lean + 8 * np.maximum(0, lean - tol)
            + 8 * low + 0.05 * (np.abs(A1 - cur[0]) + np.abs(A2 - cur[1])))


_DIRS2 = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (1, 1, 0), (-1, -1, 0), (1, -1, 0), (-1, 1, 0)]
_DIRS3 = _DIRS2 + [(0, 0, 1), (0, 0, -1), (1, 0, 1), (-1, 0, -1), (0, 1, 1), (0, -1, -1),
                   (1, 0, -1), (-1, 0, 1), (0, 1, -1), (0, -1, 1)]


def solve_ik_phi(goal, phi, q0, ranges, floor, tol, local=False, w_lean=1.0):
    """Tool tip at goal with tool direction phi (+-tol). Returns (q, miss_mm).

    local=False: coarse grid over the whole range, then a fine local search (mouse clicks).
    local=True: only the local search from q0 (gamepad: small steps, never jumps branch).
    w_lean: cost of 1 deg of lean in mm of tip error. Small (e.g. 0.2): the tip gets there
    exactly and the tool leans only as much as that needs.
    An unreachable goal ends at the closest point that keeps the direction.
    """
    r1, r2, r3 = ranges
    cur = q0
    cur_t = _clamp(tool_dir(cur) - phi, (-tol, tol))
    b = [_clamp(cur[0], r1), _clamp(cur[1], r2), cur_t]
    best = _cost(*b, goal, phi, r3, floor, tol, cur, w_lean)

    if not local:
        a1s = np.arange(r1[0], r1[1] + 1e-9, 2.0)
        a2s = np.arange(r2[0], r2[1] + 1e-9, 2.0)
        ts = np.linspace(-tol, tol, 2 * max(1, int(tol // 5)) + 1) if tol > 0 else np.array([0.0])
        A1, A2, T = np.meshgrid(a1s, a2s, ts, indexing="ij")
        C = _cost_grid(A1, A2, T, goal, phi, r3, floor, tol, cur, w_lean)
        k = int(np.argmin(C))
        if C.flat[k] < best:
            best = float(C.flat[k])
            b = [float(A1.flat[k]), float(A2.flat[k]), float(T.flat[k])]

    dirs = _DIRS3 if tol > 0 else _DIRS2
    # local (gamepad): finer last steps, so slow moves change the angles smoothly, not in 0.05s
    for step in (1.0, 0.5, 0.2, 0.1, 0.05) + ((0.02, 0.01) if local else ()):
        moved = True
        while moved:
            moved = False
            for d1, d2, d3 in dirs:
                c3 = [_clamp(b[0] + d1 * step, r1), _clamp(b[1] + d2 * step, r2),
                      _clamp(b[2] + d3 * step, (-tol, tol))]
                c = _cost(*c3, goal, phi, r3, floor, tol, cur, w_lean)
                if c < best - 1e-6:
                    best, b, moved = c, c3, True

    q = [b[0], b[1], _clamp(phi + b[2] - TOOL_OFFSET - b[0] - b[1], r3)]
    tip = chain(*q)[3]
    return q, math.hypot(goal[0] - tip[0], goal[1] - tip[1])


def ik_exact(goal, phi, bend_sign, ranges=None):
    """Closed-form IK: tip exactly at goal, tool exactly at direction phi, J3 bent to the
    bend_sign side (+1 / -1). None if out of reach, out of ranges or a joint goes below the table.

    No search, so no numerical noise: slow straight-line moves give smooth joint speeds."""
    wx = goal[0] - L4 * math.sin(rad(phi))
    wz = goal[1] - L4 * math.cos(rad(phi)) - H
    c = (wx * wx + wz * wz - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if c > 1.0 or c < -1.0:
        return None
    a2 = deg(math.acos(c)) * (1 if bend_sign >= 0 else -1)
    a1 = deg(math.atan2(wx, wz) - math.atan2(L2 * math.sin(rad(a2)), L1 + L2 * math.cos(rad(a2))))
    q = [a1, a2, phi - TOOL_OFFSET - a1 - a2]
    if ranges is not None and any(not (r[0] - 1e-6 <= v <= r[1] + 1e-6) for v, r in zip(q, ranges)):
        return None
    p = chain(*q)
    if p[1][1] < 0 or p[2][1] < 0:
        return None
    return q


def default_pose(ranges, phi, reach, z_lo, z_hi, margin=8.0):
    """The default pose: tool exactly at direction phi, tip `reach` mm out from the base axis and
    as high as possible there, inside the height band, with every joint at least `margin` degrees
    away from its limits (a joint pushed right to its limit may not physically get there).
    If that reach is impossible, the nearest reach that works. Returns (q, (x, z)) or None."""
    r = [(lo + margin, hi - margin) for lo, hi in ranges]
    if any(lo > hi for lo, hi in r):
        return None
    r1, r2, r3 = r
    a1 = np.arange(r1[0], r1[1] + 1e-9, 0.25)
    a2 = np.arange(r2[0], r2[1] + 1e-9, 0.25)
    A1, A2 = np.meshgrid(a1, a2, indexing="ij")
    A3 = phi - TOOL_OFFSET - A1 - A2
    t1, t2, t3 = np.radians(A1), np.radians(A1 + A2), np.radians(phi)
    p1z = H + L1 * np.cos(t1)
    p2z = p1z + L2 * np.cos(t2)
    x = L1 * np.sin(t1) + L2 * np.sin(t2) + L4 * np.sin(t3)
    z = p2z + L4 * np.cos(t3)
    ok = (A3 >= r3[0]) & (A3 <= r3[1]) & (z >= z_lo) & (z <= z_hi) & (p1z >= 0) & (p2z >= 0)
    if not ok.any():
        return None
    gx = float(x[ok][np.argmin(np.abs(x[ok] - reach))])  # the requested reach, or the nearest possible
    near = ok & (np.abs(x - gx) < 1.0)
    i = int(np.argmax(np.where(near, z, -1e9)))
    q0 = [float(A1.flat[i]), float(A2.flat[i]), float(A3.flat[i])]
    q, _ = solve_ik_phi((gx, float(z.flat[i])), phi, q0, r, z_lo, 0)
    tip = chain(*q)[3]
    return q, (tip[0], tip[1])


# ---- Workspace ----

WS_CELL, WS_X0, WS_Z1, WS_W, WS_H = 4, -360, 460, 180, 135  # mm per cell, grid origin and size


def workspace(ranges, phi, tol, z_lo, z_hi) -> np.ndarray:
    """Boolean grid [WS_H, WS_W]: cells the tip can reach within the joint limits and the
    height band, for the tool direction phi (None = any). Row 0 is the top (z = WS_Z1)."""
    r1, r2, r3 = ranges
    if phi is None:
        st = 1.0
        a1 = np.arange(r1[0], r1[1] + 1e-9, st)
        a2 = np.arange(r2[0], r2[1] + 1e-9, st)
        a3 = np.arange(r3[0], r3[1] + 1e-9, 3.0)
        A1, A2, A3 = np.meshgrid(a1, a2, a3, indexing="ij")
        ok = np.ones(A1.shape, bool)
    else:
        st = 1.0 if tol > 0 else 0.5
        a1 = np.arange(r1[0], r1[1] + 1e-9, st)
        a2 = np.arange(r2[0], r2[1] + 1e-9, st)
        ts = np.arange(-tol, tol + 1e-9, 2.0 if tol <= 20 else 4.0) if tol > 0 else np.array([0.0])
        A1, A2, T = np.meshgrid(a1, a2, ts, indexing="ij")
        A3 = phi + T - TOOL_OFFSET - A1 - A2
        ok = (A3 >= r3[0]) & (A3 <= r3[1])
    t1 = np.radians(A1)
    t2 = np.radians(A1 + A2)
    t3 = np.radians(A1 + A2 + A3 + TOOL_OFFSET)
    x = L1 * np.sin(t1) + L2 * np.sin(t2) + L4 * np.sin(t3)
    z = H + L1 * np.cos(t1) + L2 * np.cos(t2) + L4 * np.cos(t3)
    ok &= (z >= z_lo) & (z <= z_hi)
    i = np.floor((x[ok] - WS_X0) / WS_CELL).astype(int)
    j = np.floor((WS_Z1 - z[ok]) / WS_CELL).astype(int)
    inside = (i >= 0) & (i < WS_W) & (j >= 0) & (j < WS_H)
    grid = np.zeros((WS_H, WS_W), bool)
    grid[j[inside], i[inside]] = True
    return grid
