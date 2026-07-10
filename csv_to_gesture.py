"""Convert a pre-computed joint-angle CSV trajectory into gesture JSON,
ready to upload via the Web UI or replay through gesture_replay.cpp on the robot.

Usage:
    python csv_to_gesture.py --input path/to/arms.csv
    python csv_to_gesture.py --input path/to/arms.csv --output recordings/custom_name.json

Pipeline:
  CSV raw → clip margin 0.05rad → trajectory surgery (excise velocity spikes,
  bridge with cubic spline, preserve original timing) → gesture JSON.
"""
from __future__ import annotations
import argparse
import json
import os

import numpy as np

from gesture_joint.csv_loader import load_csv
from gesture_joint.recording_export import frames_to_recording
from gesture_joint.trajectory_surgery import surgery_frames

_JOINT_KEYS = [
    "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
]


def convert(input_csv: str, output_json: str) -> dict:
    frames_raw = load_csv(input_csv)

    # Build numpy arrays for surgery
    n = len(frames_raw)
    t_arr = np.zeros(n)
    angles_arr = np.zeros((n, 8))
    for i, (t, angles) in enumerate(frames_raw):
        t_arr[i] = t
        for j, key in enumerate(_JOINT_KEYS):
            angles_arr[i, j] = getattr(angles, key)

    # Surgery: excise velocity spikes, bridge with cubic spline
    before = _count_violations(t_arr, angles_arr)
    _, angles_arr = surgery_frames(t_arr, angles_arr)
    after = _count_violations(t_arr, angles_arr)
    if before > 0:
        print(f"[csv_to_gesture] Surgery: {before} → {after} velocity violations")

    # Convert back to frame dicts
    frames = []
    for i in range(n):
        a = {}
        for j, key in enumerate(_JOINT_KEYS):
            a[key] = round(float(angles_arr[i, j]), 4)
        frames.append({"t": round(float(t_arr[i]), 4), "angles": a})

    recording = frames_to_recording(frames)

    os.makedirs(os.path.dirname(output_json) or '.', exist_ok=True)
    with open(output_json, 'w') as f:
        json.dump(recording, f, ensure_ascii=False)

    return recording


def _count_violations(t: np.ndarray, angles: np.ndarray) -> int:
    count = 0
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt <= 0:
            continue
        for j, key in enumerate(_JOINT_KEYS):
            vel = abs(angles[i, j] - angles[i - 1, j]) / dt
            limit = 1.5 if "shoulder" in key else 2.0
            if vel > limit:
                count += 1
                break
    return count


def _default_output_path(input_csv: str) -> str:
    stem = os.path.splitext(os.path.basename(input_csv))[0]
    return os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'recordings', f'{stem}.json')


def main():
    p = argparse.ArgumentParser(description="Convert joint-angle CSV to gesture JSON")
    p.add_argument('--input',  required=True, help='Path to input CSV')
    p.add_argument('--output', default=None,
                   help='Path to output JSON (default: recordings/<input_stem>.json)')
    args = p.parse_args()

    output_path = args.output or _default_output_path(args.input)
    recording = convert(args.input, output_path)

    meta = recording['metadata']
    print(f"[csv_to_gesture] {meta['frame_count']} frames, "
          f"{meta['duration_s']:.1f}s -> {output_path}")


if __name__ == '__main__':
    main()
