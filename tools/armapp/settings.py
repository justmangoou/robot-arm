"""Settings, kept in settings.json at the repo root (the browser's localStorage equivalent).
Unknown or broken files fall back to the defaults."""
from __future__ import annotations

import json
import os
from pathlib import Path

from .kinematics import DEFAULT_UPRIGHT

PATH = Path(__file__).resolve().parents[2] / "settings.json"  # repo root

DEFAULTS = {
    "upright": dict(DEFAULT_UPRIGHT),  # servo angles of the upright pose (from SETHOME/SETREACH)
    "trim": {},                        # wrist correction found by eye
    "wrist_cal": [],                   # [[a1+a2, wrist trim], ...]: the same, per pose (interpolated)
    "scale": {},                       # servo deg per real deg, per joint (full calibration; missing = 1)
    "flip": {"shoulder": True},        # joints whose servo turns opposite to the drawing
    "tool_mode": "180",                # "180" down, "90" flat, "keep", "free"
    "z_min": 50.0, "z_max": 220.0,     # working height band of the tool tip, mm
    "tilt": 0.0,                       # allowed lean off the tool direction, deg (0 = always exact)
    "lift_mm": 20.0,
    "default_reach": 120.0,            # mm: how far out the tip is in the default pose
    "tool_len": 114.5,                 # mm: wrist axis to the suction cup face (L4)
    "heights": [90, 95],               # mm: tip height presets (stick clicks)
    "safe_pose": None,                 # servo angles [shoulder, elbow, wrist] LB + RB + D-pad right goes to (None: default pose)
    "pad": {"enabled": True, "tip_speed": 200.0, "base_speed": 90.0, "j5_speed": 60.0, "j5_carry_speed": 12, "hop_mm": 2,
            "wrist_lag_ms": 60},  # left stick: the wrist command waits this long (light servo, reacts first)
}


def load() -> dict:
    data = json.loads(json.dumps(DEFAULTS))
    try:
        saved = json.loads(PATH.read_text(encoding="utf-8"))
        for k, v in saved.items():
            if isinstance(v, dict) and isinstance(data.get(k), dict):
                data[k].update(v)
            else:  # keys without a default (taught points "pick", master arm "master") are kept too
                data[k] = v
    except (OSError, ValueError):
        pass
    return data


OWNED_ELSEWHERE = ("master",)  # written by the master arm tools (master_sim, pin finder), not the arm app


def save_app(data: dict) -> None:
    """The arm app's save: its copy is from start-up, so keys the master tools own are taken from
    the file as it is now (the master sim page may have taken a new home meanwhile)."""
    disk = load()
    for key in OWNED_ELSEWHERE:
        if key in disk:
            data[key] = disk[key]
    save(data)


def save(data: dict) -> None:
    try:
        PATH.parent.mkdir(parents=True, exist_ok=True)
        tmp = PATH.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
        tmp.replace(PATH)
    except OSError:
        pass
