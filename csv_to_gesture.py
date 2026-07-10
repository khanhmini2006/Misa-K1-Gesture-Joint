"""Convert a pre-computed joint-angle CSV trajectory into gesture JSON,
ready to upload via the Web UI or replay through gesture_replay.cpp on the robot.

Usage:
    python csv_to_gesture.py --input path/to/arms.csv
    python csv_to_gesture.py --input path/to/arms.csv --output recordings/custom_name.json
    python csv_to_gesture.py --input path/to/arms.csv --time-scale   # stretch spikes to safe velocity
"""
from __future__ import annotations
import argparse
import json
import os

from gesture_joint.csv_loader import load_csv
from gesture_joint.recording_export import angles_to_frame, frames_to_recording
from gesture_joint.time_scaler import time_scale_frames


def convert(input_csv: str, output_json: str, time_scale: bool = False) -> dict:
    frames_raw = load_csv(input_csv)

    if time_scale:
        frames = time_scale_frames(frames_raw)
    else:
        frames = [angles_to_frame(t, angles) for t, angles in frames_raw]

    recording = frames_to_recording(frames)

    os.makedirs(os.path.dirname(output_json) or '.', exist_ok=True)
    with open(output_json, 'w') as f:
        json.dump(recording, f, ensure_ascii=False)

    return recording


def _default_output_path(input_csv: str) -> str:
    stem = os.path.splitext(os.path.basename(input_csv))[0]
    return os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'recordings', f'{stem}.json')


def main():
    p = argparse.ArgumentParser(description="Convert joint-angle CSV to gesture JSON")
    p.add_argument('--input',  required=True, help='Path to input CSV')
    p.add_argument('--output', default=None,
                   help='Path to output JSON (default: recordings/<input_stem>.json)')
    p.add_argument('--time-scale', action='store_true',
                   help='Stretch trajectory time to eliminate velocity spikes (preserves spatial path)')
    args = p.parse_args()

    output_path = args.output or _default_output_path(args.input)
    recording = convert(args.input, output_path, time_scale=args.time_scale)

    meta = recording['metadata']
    print(f"[csv_to_gesture] {meta['frame_count']} frames, "
          f"{meta['duration_s']:.1f}s -> {output_path}")
    if args.time_scale:
        print(f"[csv_to_gesture] time-scaling enabled — velocity spikes eliminated")


if __name__ == '__main__':
    main()
