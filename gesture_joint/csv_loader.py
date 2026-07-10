"""Load pre-computed joint-angle trajectories from CSV.

Input CSV must have a header row with these 9 columns (order-independent,
extra columns ignored): t, l_shoulder_pitch, l_shoulder_roll, l_elbow_pitch,
l_elbow_yaw, r_shoulder_pitch, r_shoulder_roll, r_elbow_pitch, r_elbow_yaw.

Angles are clipped to [urdf_min, urdf_max] from joint_limits.yaml — the same
bounds gesture_replay.cpp enforces via kArmLimits, not the tighter
safe_min/safe_max (those exist to tame live MediaPipe jitter and would
needlessly distort an already-smooth offline trajectory).
"""
from __future__ import annotations
import csv
import math
import os

import yaml

from .joint_mapper import JointAngles

REQUIRED_COLUMNS = [
    "t", "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
]
_JOINT_COLUMNS = REQUIRED_COLUMNS[1:]

_DEFAULT_LIMITS_PATH = os.path.join(os.path.dirname(__file__), 'configs', 'joint_limits.yaml')
_CLIP_MARGIN = 0.05  # rad — safety buffer from URDF hard limits (avoids PID saturation)


def load_csv(path: str, limits_path: str = _DEFAULT_LIMITS_PATH
             ) -> list[tuple[float, JointAngles]]:
    with open(limits_path) as f:
        limits = yaml.safe_load(f)['joints']

    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames or []
        missing = [c for c in REQUIRED_COLUMNS if c not in fieldnames]
        if missing:
            raise ValueError(f"CSV missing required columns: {missing}")

        rows = list(reader)

    if not rows:
        raise ValueError(f"CSV has no data rows: {path}")

    frames: list[tuple[float, JointAngles]] = []
    prev_t = None
    for row_num, row in enumerate(rows, start=1):
        try:
            t = float(row['t'])
            values = {col: float(row[col]) for col in _JOINT_COLUMNS}
        except (ValueError, TypeError) as e:
            raise ValueError(f"CSV row {row_num}: could not parse float value ({e})")

        if not math.isfinite(t) or any(not math.isfinite(v) for v in values.values()):
            raise ValueError(f"CSV row {row_num}: non-finite value (NaN/Inf) not allowed")

        if prev_t is not None and t <= prev_t:
            raise ValueError(
                f"CSV row {row_num}: t={t} is not strictly increasing "
                f"(previous t={prev_t})")
        prev_t = t

        clipped = {}
        for col in _JOINT_COLUMNS:
            lo = limits[col]['urdf_min'] + _CLIP_MARGIN
            hi = limits[col]['urdf_max'] - _CLIP_MARGIN
            clipped[col] = max(lo, min(hi, values[col]))

        frames.append((t, JointAngles(valid=True, **clipped)))

    return frames
