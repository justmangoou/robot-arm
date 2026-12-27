"""Full angle calibration: fit servo angle <-> real joint angle from phone measurements (no Qt here).

The servos do not report their angle: every "joint angle" in the app, J4 included, is the angle that
was COMMANDED. The only way to know the real one is to measure it. Each row holds the servo angles
sent (shoulder, elbow, wrist) and what was measured on the standing arm:
  up    upper arm (shoulder -> elbow) from vertical, + = leaning forward
  fore  forearm (elbow -> wrist) from horizontal, + = the wrist end higher
  tool  tool body from vertical, + = bottom end in towards the base (real tool direction - 180)
  h     height of the suction cup face above the table the base stands on, mm (ruler; optional)
kind: "arm" = normal pose; "j4" = same arm pose, only the wrist turned, reached from the small-angle
side; "j4back" = the same angle reached from the other side (difference = play of J4).

Result: per joint servo = upright + sign * scale * tilt. The wrist gets a slope over the forearm
direction only if the measurements show it is needed; never a table with one point per pose: that
follows the +-1 deg of measuring noise, and every corner in it is a sudden change of wrist speed. The height is never fitted: it is the independent check that the
angles were measured correctly.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import kinematics as k

MIN_ARM = 4         # rows with upper arm + forearm needed to move the shoulder / elbow
MIN_TOOL = 4        # arm rows that also have the tool measured, needed for the wrist
SCALE_ROWS = 6      # below this many rows only the offset is fitted, not the scale
SCALE_SPAN = 30.0   # deg: and the joint must have moved at least this much
SCALE_ERR = 0.06    # and the scale must be known at least this well (standard error)
J4_ROWS, J4_SPAN = 4, 16.0
SCALE_LO, SCALE_HI = 0.80, 1.20
LINE_GAIN = 0.85     # the wrist gets a slope over the poses only if that cuts the held-out error to this share
OUTLIER = 5.0       # deg: a row this far off the fit should be measured again


@dataclass
class Result:
    ok: bool
    msg: list = field(default_factory=list)      # what is missing / warnings, for the user
    upright: dict = field(default_factory=dict)
    scale: dict = field(default_factory=dict)
    wrist: list = field(default_factory=list)
    redo: dict = field(default_factory=dict)     # row name -> why it should be measured again
    play: float | None = None                    # deg, J4
    before: dict = field(default_factory=dict)   # "up", "fore", "tool" rms deg; "tip", "h" mean mm
    after: dict = field(default_factory=dict)


def real_tilts(r):
    """(shoulder, elbow) tilt as measured, None if not both are there."""
    if r.get("up") is None or r.get("fore") is None or not r.get("servo"):
        return None
    return r["up"], 90.0 - r["fore"] - r["up"]


def expected(cal, servo):
    """What the phone should read at these servo angles if the calibration were right."""
    q = cal.tilts(servo)
    return {"up": q[0], "fore": 90.0 - q[0] - q[1], "tool": k.tool_dir(q) - 180.0, "h": k.chain(*q)[3][1]}


def _line(a, s, sign, scale):
    """servo = u + sign * g * a. Returns (u, g, scale_fitted)."""
    a, s = np.asarray(a, float), np.asarray(s, float)
    if len(a) >= SCALE_ROWS and np.ptp(a) >= SCALE_SPAN:
        A = np.c_[np.ones_like(a), sign * a]
        (u, g), *_ = np.linalg.lstsq(A, s, rcond=None)
        res = s - A @ (u, g)
        err = np.sqrt(res @ res / (len(a) - 2) / ((a - a.mean()) ** 2).sum())
        if SCALE_LO <= g <= SCALE_HI and err <= SCALE_ERR:
            return float(u), float(g), True
    return float(np.mean(s - sign * scale * a)), scale, False


def _wrist_rest(pts):
    """(upright, table) of the wrist from [(forearm direction, servo offset needed)]: one constant, or a
    straight slope (two table points far outside the working range) if it predicts unseen poses better."""
    a, y = pts[:, 0] - 90.0, pts[:, 1]

    def held_out(M):
        H = M @ np.linalg.pinv(M)
        return float(np.sqrt(np.mean(((y - H @ y) / np.maximum(1e-6, 1 - np.diag(H))) ** 2)))

    one = np.ones_like(a)
    M = np.c_[one, a]
    if len(a) >= SCALE_ROWS and np.ptp(a) >= SCALE_SPAN and held_out(M) < LINE_GAIN * held_out(np.c_[one]):
        c, m = np.linalg.lstsq(M, y, rcond=None)[0]
        u = round(float(c), 1)
        return u, [[d, round(float(c + m * (d - 90.0)) - u, 3)] for d in (20.0, 160.0)]
    return round(float(y.mean()), 1), []


def score(cal, rows):
    """How far the calibration is from the measurements."""
    d = {"up": [], "fore": [], "tool": [], "tip": [], "h": []}
    for r in rows:
        if r.get("kind", "arm") != "arm" or not r.get("servo"):
            continue
        e = expected(cal, r["servo"])
        for key in ("up", "fore", "tool"):
            if r.get(key) is not None:
                d[key].append(r[key] - e[key])
        t = real_tilts(r)
        if t:  # wrist left out (tool taken as vertical): the error of shoulder + elbow at the tip
            q = cal.tilts(r["servo"])
            m, p = k.chain(q[0], q[1], 0.0)[2], k.chain(*t, 0.0)[2]
            d["tip"].append(np.hypot(m[0] - p[0], m[1] - p[1]))
        if r.get("h") is not None:
            d["h"].append(abs(r["h"] - e["h"]))
    out = {key: float(np.sqrt(np.mean(np.square(d[key])))) for key in ("up", "fore", "tool") if d[key]}
    out.update({key: float(np.mean(d[key])) for key in ("tip", "h") if d[key]})
    return out


def fit(cal, rows) -> Result:
    arm = [r for r in rows if r.get("kind", "arm") == "arm" and real_tilts(r)]
    tool = [r for r in rows if r.get("kind", "arm") == "arm" and r.get("servo") and r.get("tool") is not None]
    res = Result(False)
    if len(arm) < MIN_ARM:
        res.msg.append(f"Cần ít nhất {MIN_ARM} tư thế có đủ số đo ① tay trên và ② cẳng tay (đang có {len(arm)}).")
    if len(tool) < MIN_TOOL:
        res.msg.append(f"Cần ít nhất {MIN_TOOL} tư thế có số đo ③ thân đầu hút (đang có {len(tool)}).")
    if res.msg:
        return res

    up, scale = dict(cal.upright), dict(cal.scale)
    A = np.array([real_tilts(r) for r in arm])
    S = np.array([r["servo"] for r in arm], float)
    for i, (n, vn) in enumerate((("shoulder", "Vai"), ("elbow", "Khuỷu"))):
        u, g, fitted = _line(A[:, i], S[:, i], cal.sign(n), cal.gain(n))
        up[n], scale[n] = round(u, 1), round(g, 4)
        if not fitted:
            res.msg.append(f"{vn}: chưa đủ dữ liệu tin cậy để sửa tỉ lệ, chỉ sửa độ lệch cố định. Đo thêm tư thế thì tốt hơn.")

    # J4 alone: how much the tool really turns per degree commanded, with the arm standing still
    s3, g3 = cal.sign("wrist"), cal.gain("wrist")
    j4 = [r for r in rows if r.get("kind") == "j4" and r.get("servo") and r.get("tool") is not None]
    if len(j4) >= J4_ROWS and np.ptp([r["servo"][2] for r in j4]) >= J4_SPAN:
        x, y = np.array([r["servo"][2] for r in j4], float), np.array([r["tool"] for r in j4], float)
        b, c = np.polyfit(x, y, 1)
        g = s3 / b if abs(b) > 1e-6 else 0.0
        if g < 0:
            res.msg.append("J4 quay NGƯỢC chiều app đang hiểu, hoặc cột ③ của các dòng J4 gõ sai dấu. Kiểm tra trước khi áp dụng.")
            return res
        if SCALE_LO <= g <= SCALE_HI:
            g3 = float(g)
            for r, e in zip(j4, y - (b * x + c)):
                if abs(e) > 3.0:
                    res.redo[r["name"]] = f"lệch {e:+.1f}° so với đường thẳng của J4"
        else:
            res.msg.append(f"J4: tỉ lệ đo được {g:.2f} là vô lý, giữ {g3:.2f}. Đo lại các dòng J4.")
        for r in rows:
            if r.get("kind") == "j4back" and r.get("servo") and r.get("tool") is not None:
                near = min(j4, key=lambda q: abs(q["servo"][2] - r["servo"][2]))
                if abs(near["servo"][2] - r["servo"][2]) < 0.5:
                    res.play = abs(r["tool"] - near["tool"])
    else:
        res.msg.append("J4: chưa đủ các dòng J4 nên chưa sửa tỉ lệ cổ tay, chỉ sửa góc bù theo tư thế.")
    scale["wrist"] = round(g3, 4)

    # Wrist servo that would have held the tool vertical at each measured pose, and what is left of
    # it after one straight line: that rest is the table over the forearm direction (a1 + a2).
    base = k.Calib(up, {}, cal.flip, [], scale)
    pts = []
    for r in tool:
        t = [base.tilt(n, v) for n, v in zip(k.ARM[:2], r["servo"])]
        need = r["servo"][2] - s3 * g3 * r["tool"]
        a12 = t[0] + t[1]
        pts.append((a12, need - s3 * g3 * (180.0 - k.TOOL_OFFSET - a12)))
    up["wrist"], res.wrist = _wrist_rest(np.array(pts))

    new = k.Calib(up, {}, cal.flip, res.wrist, scale)
    names = {"up": "①", "fore": "②", "tool": "③"}
    for r in arm + [t for t in tool if t not in arm]:
        e = expected(new, r["servo"])
        bad = [f"{names[c]} {abs(r[c] - e[c]):.1f}°" for c in names if r.get(c) is not None and abs(r[c] - e[c]) > OUTLIER]
        if bad:
            res.redo[r["name"]] = "lệch khỏi các dòng khác: " + ", ".join(bad)
    res.upright, res.scale = up, scale
    res.before, res.after = score(cal, rows), score(new, rows)
    if "h" in res.after and res.after["h"] > res.before["h"] + 3.0:
        res.msg.append("Thước đo độ cao KHÔNG khớp với số đo góc: áp dụng xong độ cao sẽ sai hơn trước. "
                       "Thường do điện thoại không đặt song song đường nối hai tâm khớp, hoặc gõ sai dấu. Kiểm tra lại.")
        return res
    lim = [f"{n} {v:.1f}°" for n, v in up.items() if n in k.ARM and not 0.0 <= v <= 180.0]
    if lim:
        res.msg.append("Góc dựng đứng tính ra nằm ngoài tầm servo (" + ", ".join(lim) + "). Kiểm tra lại số đo.")
        return res
    res.ok = True
    return res


def move_point(old, new, x, z):
    """Where a tip point taught with the old calibration (tool vertical) really is, in the new one:
    same servo angles for shoulder and elbow, tool vertical again. None if it cannot be computed."""
    q = k.ik_exact((x, z), 180.0, 1)
    if q is None:
        return None
    t = new.tilts(old.servos(q))
    p = k.chain(*t)[2]
    return p[0], p[1] - k.L4
