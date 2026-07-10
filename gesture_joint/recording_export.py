"""Serialize JointAngles recording buffer to JSON-compatible dict."""
from __future__ import annotations
from datetime import datetime
from gesture_joint.joint_mapper import JointAngles

try:
    from scipy.signal import savgol_filter
    _SG_AVAILABLE = True
except ImportError:
    _SG_AVAILABLE = False

_SG_WINDOW = 11       # must be odd, > polyorder
_SG_POLYORDER = 3

_JOINT_KEYS = [
    "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
]

def _smooth_frames(frames: list[dict]) -> list[dict]:
    """Apply Savitzky-Golay filter to suppress velocity noise."""
    if not _SG_AVAILABLE or len(frames) < _SG_WINDOW:
        return frames
    for j in _JOINT_KEYS:
        series = [f["angles"][j] for f in frames]
        smoothed = savgol_filter(series, _SG_WINDOW, _SG_POLYORDER).tolist()
        for i, f in enumerate(frames):
            f["angles"][j] = round(smoothed[i], 4)
    return frames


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
    frames = _smooth_frames(frames)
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
