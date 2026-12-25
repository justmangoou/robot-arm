"""Live shake overlay: watches the arm with a RealSense D435i and shows how smoothly it moves.

    python tools/shake_cam.py [--out DIR] [--near M] [--far M] [--seconds S]
    needs: pip install pyrealsense2 opencv-python numpy pillow

Only looks at the arm, never talks to it, so it runs next to arm_app.py. Points on the arm are
followed at 60 fps; the depth image drops everything nearer / farther than the arm (people behind).
Shake = what is left of a point's path after its smooth part (a parabola fitted over FIT_S) is
taken away, in mm. Every run saves the point tracks, so runs before / after a change can be compared.

Keys: Q quit, R pick new points. Drag a box with the mouse: watch only that area.
"""
from __future__ import annotations

import argparse
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 640, 480, 60
SLOTS = 90            # points followed at once
FIT_S = 0.40          # s: motion slower than this is "movement", faster is "shake"
TRAIL = 30            # frames of path drawn behind each point
SHAKE_OK, SHAKE_BAD = 0.15, 0.8   # mm rms: fully green below, fully red above
MOVING = 8.0          # mm/s: a point slower than this counts as standing still
GRAPH_S = 12          # s of graph
SCALE = 2             # window size / camera size
GRAPH_H = 170         # px
WIN = "Do rung tay may"


def font(size):
    try:
        return ImageFont.truetype("arial.ttf", size)
    except OSError:
        return ImageFont.load_default()


def color(shake):
    """BGR, green (smooth) through yellow to red (shaking)."""
    f = float(np.clip((shake - SHAKE_OK) / (SHAKE_BAD - SHAKE_OK), 0, 1))
    return (40, int(220 * min(1, 2 - 2 * f)), int(240 * min(1, 2 * f)))


class Tracks:
    """SLOTS image points followed from frame to frame, with their recent history."""

    def __init__(self, fx):
        self.fx = fx
        self.p = np.full((SLOTS, 2), np.nan, np.float32)
        self.z = np.full(SLOTS, np.nan, np.float32)           # m
        self.age = np.zeros(SLOTS, int)
        self.hist = deque(maxlen=max(int(FIT_S * FPS) + 5, TRAIL))
        self.times = deque(maxlen=self.hist.maxlen)
        self.prev = None

    def clear(self):
        self.p[:] = np.nan
        self.age[:] = 0

    def update(self, t, gray, mask=None, depth=None):
        """mask + depth come only every few frames (aligning depth is slow): then points that left
        the arm are dropped, new ones picked, distances refreshed."""
        live = np.flatnonzero(~np.isnan(self.p[:, 0]))
        if self.prev is not None and len(live):
            a = self.p[live].reshape(-1, 1, 2)
            kw = dict(winSize=(17, 17), maxLevel=3)
            b, ok, _ = cv2.calcOpticalFlowPyrLK(self.prev, gray, a, None, **kw)
            back, ok2, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev, b, None, **kw)
            good = (ok[:, 0] == 1) & (ok2[:, 0] == 1) & (np.linalg.norm(back - a, axis=2)[:, 0] < 0.5)
            q = b[:, 0]
            xi = np.clip(q.round().astype(int), 0, [W - 1, H - 1])
            if mask is not None:
                good &= mask[xi[:, 1], xi[:, 0]] > 0
            self.p[live] = np.where(good[:, None], q, np.nan)
            self.age[live] = np.where(good, self.age[live] + 1, 0)
        if mask is not None:
            free = np.flatnonzero(np.isnan(self.p[:, 0]))
            if len(free):
                m = mask.copy()
                for x, y in self.p[~np.isnan(self.p[:, 0])]:
                    cv2.circle(m, (int(x), int(y)), 9, 0, -1)
                new = cv2.goodFeaturesToTrack(gray, len(free), 0.01, 9, mask=m)
                for i, q in zip(free, [] if new is None else new[:, 0]):
                    self.p[i], self.age[i] = q, 1
            for i in np.flatnonzero(~np.isnan(self.p[:, 0])):
                x, y = np.clip(self.p[i].round().astype(int), 0, [W - 1, H - 1])
                if depth[y, x] > 0:
                    self.z[i] = depth[y, x] if self.age[i] <= 1 or np.isnan(self.z[i]) else 0.9 * self.z[i] + 0.1 * depth[y, x]
        self.prev = gray
        self.hist.append(self.p.copy())
        self.times.append(t)

    def measure(self):
        """(speed mm/s, shake mm rms) per slot; NaN where a point is too new."""
        # The window is FIT_S of camera time, not a number of frames: the result must not depend
        # on the frame rate.
        t = np.array(self.times)
        n = int(np.count_nonzero(t >= t[-1] - FIT_S)) if len(t) else 0
        if n < 8 or t[-1] - t[-n] < 0.8 * FIT_S:
            return np.full(SLOTS, np.nan), np.full(SLOTS, np.nan)
        t = t[-n:]
        P = np.array([self.hist[i] for i in range(-n, 0)])
        P[:, self.age <= n] = np.nan
        mm = self.z * 1000 / self.fx
        # Fit against the camera's own timestamps: a dropped frame must not look like a jerk.
        A = np.vander((t - t.mean()) / (t[-1] - t[0]), 3)
        resid = np.eye(n) - A @ np.linalg.pinv(A)   # removes the best parabola
        r = np.einsum("ij,jkl->ikl", resid, P)
        shake = np.sqrt((r ** 2).sum(2).mean(0)) * mm
        speed = np.linalg.norm(P[-1] - P[0], axis=1) * mm / (t[-1] - t[0])
        return speed, shake


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="shake_runs")
    ap.add_argument("--near", type=float, default=0.30)
    ap.add_argument("--far", type=float, default=1.10)
    ap.add_argument("--box", type=int, nargs=4, metavar=("X0", "Y0", "X1", "Y1"),
                    help="area watched, camera pixels (or drag with the mouse)")
    ap.add_argument("--seconds", type=float, default=0, help="stop by itself (0 = until Q)")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = out / time.strftime("%Y%m%d_%H%M%S")

    pipe, conf = rs.pipeline(), rs.config()
    conf.enable_stream(rs.stream.color, W, H, rs.format.bgr8, FPS)
    conf.enable_stream(rs.stream.depth, W, H, rs.format.z16, FPS)
    prof = pipe.start(conf)
    for s in prof.get_device().query_sensors():
        if s.is_color_sensor() and s.supports(rs.option.auto_exposure_priority):
            s.set_option(rs.option.auto_exposure_priority, 0)   # keep 60 fps in dim light
    unit = prof.get_device().first_depth_sensor().get_depth_scale()
    fx = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics().fx
    align = rs.align(rs.stream.color)
    tr = Tracks(fx)

    box = list(args.box or (0, 0, W, H))
    lock = threading.Lock()
    drag = {}

    def mouse(ev, x, y, *_):
        x, y = int(np.clip(x / SCALE, 0, W)), int(np.clip(y / SCALE, 0, H))
        if ev == cv2.EVENT_LBUTTONDOWN:
            drag["a"] = drag["b"] = (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and "a" in drag:
            drag["b"] = (x, y)
        elif ev == cv2.EVENT_LBUTTONUP and "a" in drag:
            (x0, y0), (x1, y1) = drag.pop("a"), (x, y)
            drag.clear()
            big = abs(x1 - x0) > 15 and abs(y1 - y0) > 15
            box[:] = [min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)] if big else [0, 0, W, H]
            with lock:
                tr.clear()

    cv2.namedWindow(WIN)
    cv2.setMouseCallback(WIN, mouse)
    big_f, small_f = font(30), font(17)
    graph = deque(maxlen=GRAPH_S * 20)
    log = open(f"{stem}_tracks.f64", "wb")   # per frame, float64: t, then SLOTS x (x, y, depth m, age)
    video = cv2.VideoWriter(f"{stem}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), 20,
                            (W * SCALE, H * SCALE + GRAPH_H))
    np.savez(f"{stem}_meta.npz", fx=fx, slots=SLOTS, fps=FPS)
    kernel = np.ones((7, 7), np.uint8)
    stop, state = threading.Event(), {"n": 0, "err": None}

    def follow():
        """Camera thread: every frame is measured and logged, however slow the drawing is."""
        n = 0
        try:
            while not stop.is_set():
                fr = pipe.wait_for_frames()
                full = n % 10 == 0
                if full:
                    fr = align.process(fr)
                c, d = fr.get_color_frame(), fr.get_depth_frame()
                if not c or not d:
                    continue
                t = c.get_timestamp() / 1000
                img = np.asanyarray(c.get_data()).copy()
                gray, mask, depth = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), None, None
                if full:
                    raw = np.asanyarray(d.get_data())
                    near = cv2.inRange(raw, int(args.near / unit), int(args.far / unit))
                    mask = np.zeros_like(near)
                    y, x = slice(box[1], box[3]), slice(box[0], box[2])
                    mask[y, x] = cv2.morphologyEx(near, cv2.MORPH_CLOSE, kernel)[y, x]
                    depth = raw * np.float32(unit)
                with lock:
                    tr.update(t, gray, mask, depth)
                    state["img"] = img
                    n += 1
                    state["n"] = n
                np.concatenate([[t % 1e5], np.column_stack([tr.p, tr.z, tr.age]).ravel()]).astype("<f8").tofile(log)
        except Exception as e:  # shown by the main thread
            state["err"] = e
            stop.set()

    th = threading.Thread(target=follow, daemon=True)
    th.start()
    peak, drawn, t_start = 0.0, 0, time.monotonic()
    next_draw = t_start
    try:
        while not stop.is_set():
            next_draw = max(next_draw + 0.05, time.monotonic())
            while time.monotonic() < next_draw - 0.002:
                time.sleep(0.002)
            with lock:
                if "img" not in state or state["n"] == drawn:
                    continue
                drawn, img = state["n"], state["img"]
                speed, shake = tr.measure()
                p, age, trail = tr.p.copy(), tr.age.copy(), list(tr.hist)[-TRAIL:]
            go = speed > MOVING
            moving = np.count_nonzero(go) >= 4
            use = go if moving else ~np.isnan(shake)
            val = float(np.median(shake[use])) if use.any() else float("nan")
            v = float(np.median(speed[use])) if use.any() else float("nan")
            graph.append((val, moving))
            if moving:
                peak = max(peak, val)

            view = cv2.resize(cv2.convertScaleAbs(img, alpha=0.75), None, fx=SCALE, fy=SCALE)
            trail = np.array(trail)
            for i in np.flatnonzero(~np.isnan(p[:, 0])):
                col = (150, 150, 150) if np.isnan(shake[i]) else color(shake[i])
                k = min(len(trail), age[i])
                if k > 1 and speed[i] > MOVING:
                    cv2.polylines(view, [(trail[-k:, i] * SCALE).round().astype(np.int32)], False, col, 2, cv2.LINE_AA)
                cv2.circle(view, tuple((p[i] * SCALE).round().astype(int).tolist()), 4, col, -1, cv2.LINE_AA)
            if box != [0, 0, W, H]:
                cv2.rectangle(view, (box[0] * SCALE, box[1] * SCALE), (box[2] * SCALE, box[3] * SCALE), (255, 200, 80), 1)
            if "a" in drag:
                cv2.rectangle(view, tuple(c * SCALE for c in drag["a"]), tuple(c * SCALE for c in drag["b"]), (255, 255, 255), 1)

            g = np.full((GRAPH_H, W * SCALE, 3), 28, np.uint8)
            top = 2.0   # mm at the top of the graph
            y_of = lambda mm: int(GRAPH_H - 8 - min(mm, top) / top * (GRAPH_H - 40))
            for mm in (0.5, 1.0, 2.0):
                cv2.line(g, (0, y_of(mm)), (W * SCALE, y_of(mm)), (70, 70, 70), 1)
            step = W * SCALE / graph.maxlen
            pts = [(int(i * step), a, m) for i, (a, m) in enumerate(graph)]
            for (xa, a, _), (xb, b, m) in zip(pts, pts[1:]):
                if not np.isnan(a) and not np.isnan(b):
                    cv2.line(g, (xa, y_of(a)), (xb, y_of(b)), color(b) if m else (130, 130, 130), 2, cv2.LINE_AA)
            frame = np.vstack([view, g])
            pil = Image.fromarray(frame[:, :, ::-1])
            dr = ImageDraw.Draw(pil)
            dr.rectangle((0, 0, 470, 84), fill=(20, 20, 20))
            rgb = tuple(reversed(color(val))) if val == val else (160, 160, 160)
            dr.text((12, 6), f"Rung: {val:.2f} mm" if val == val else "Rung: đang đo…", font=big_f, fill=rgb)
            dr.text((12, 50), (f"Đang chạy {v:.0f} mm/s" if moving else "Đang đứng yên")
                    + f"   ·   lớn nhất khi chạy: {peak:.2f} mm", font=small_f, fill=(230, 230, 230))
            y0 = H * SCALE
            dr.text((12, y0 + 4), f"Độ rung {GRAPH_S} giây gần nhất (mm). Xám = đứng yên.   "
                    "Kéo chuột: chọn vùng đo · R: chọn lại điểm · Q: thoát", font=small_f, fill=(200, 200, 200))
            for mm in (0.5, 1.0, 2.0):
                dr.text((W * SCALE - 60, y0 + y_of(mm) - 9), f"{mm:g} mm", font=small_f, fill=(150, 150, 150))
            frame = np.asarray(pil)[:, :, ::-1].copy()
            video.write(frame)
            cv2.imshow(WIN, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("r"):
                with lock:
                    tr.clear()
                peak = 0.0
            if args.seconds and time.monotonic() - t_start > args.seconds:
                break
    finally:
        stop.set()
        th.join(2)
        pipe.stop()
        log.close()
        video.release()
        cv2.destroyAllWindows()
        if state["err"]:
            print("camera error:", state["err"])
        print(f"{state['n']} frames in {time.monotonic() - t_start:.1f} s, saved {stem}*")


if __name__ == "__main__":
    main()
