"""Serialize JointAngles recording buffer to JSON-compatible dict."""
from __future__ import annotations
from datetime import datetime
from gesture_joint.joint_mapper import JointAngles


def angles_to_frame(t: float, angles: JointAngles) -> dict:
    return {
        "t": round(t, 4),
        "angles": {
            "l_shoulder_pitch": round(angles.l_shoulder_pitch, 4),
            "l_shoulder_roll":  round(angles.l_shoulder_roll,  4),
            "l_elbow_pitch":    round(angles.l_elbow_pitch,    4),
            "l_elbow_yaw":      round(angles.l_elbow_yaw,      4),
            "r_shoulder_pitch": round(angles.r_shoulder_pitch, 4),
            "r_shoulder_roll":  round(angles.r_shoulder_roll,  4),
            "r_elbow_pitch":    round(angles.r_elbow_pitch,    4),
            "r_elbow_yaw":      round(angles.r_elbow_yaw,      4),
        },
    }


def frames_to_recording(frames: list[dict]) -> dict:
    n = len(frames)
    duration = round(frames[-1]["t"], 4) if n > 0 else 0.0
    fps = round(n / duration, 1) if duration > 0 else 0.0
    return {
        "metadata": {
            "fps": fps,
            "frame_count": n,
            "duration_s": duration,
            "created_at": datetime.now().isoformat(timespec="seconds"),
        },
        "frames": frames,
    }
