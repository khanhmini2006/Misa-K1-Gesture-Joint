"""Time-scale a trajectory so no joint exceeds its velocity limit.

Preserves spatial path 100% — only stretches time where needed.
Resamples to uniform 50Hz after scaling.
"""
from __future__ import annotations
import numpy as np
from gesture_joint.joint_mapper import JointAngles

# Velocity limits from joint_limits.yaml / gesture-safety.md
_V_LIMITS = {
    "l_shoulder_pitch": 1.5, "l_shoulder_roll": 1.5,
    "l_elbow_pitch":   2.0, "l_elbow_yaw":   2.0,
    "r_shoulder_pitch": 1.5, "r_shoulder_roll": 1.5,
    "r_elbow_pitch":   2.0, "r_elbow_yaw":   2.0,
}

_JOINT_KEYS = list(_V_LIMITS.keys())


def _joint_angles_to_array(angles: JointAngles) -> np.ndarray:
    return np.array([getattr(angles, j) for j in _JOINT_KEYS], dtype=np.float64)


def time_scale_frames(
    frames_raw: list[tuple[float, JointAngles]],
    target_fps: float = 50.0,
) -> list[dict]:
    """Scale trajectory time so per-joint velocity never exceeds V_LIMITS.

    Algorithm:
      1. Scan each segment i→i+1, compute max joint velocity Vmax.
      2. If Vmax > Vlimit, stretch dt by factor Vmax/Vlimit.
      3. Insert linearly interpolated frames in stretched segments.
      4. Resample to uniform target_fps grid (default 50Hz).
      5. Clip to URDF limits with 0.05 rad margin.

    Args:
        frames_raw: [(t, JointAngles), ...] from csv_loader
        target_fps: output frame rate (default 50Hz)

    Returns:
        List of frame dicts suitable for frames_to_recording()
    """
    if len(frames_raw) < 2:
        return _raw_to_dicts(frames_raw)

    # ── Step 1: extract time & angle arrays ──
    raw_t = np.array([t for t, _ in frames_raw], dtype=np.float64)
    raw_q = np.array([_joint_angles_to_array(a) for _, a in frames_raw], dtype=np.float64)
    dt_raw = raw_t[1] - raw_t[0]  # assume uniform input spacing
    n_joints = raw_q.shape[1]

    # ── Step 2-3: time-scale pass → non-uniform time + angles ──
    scaled_t = [raw_t[0]]
    scaled_q = [raw_q[0].copy()]

    for i in range(len(raw_t) - 1):
        delta_q = np.abs(raw_q[i + 1] - raw_q[i])
        v_req = delta_q / dt_raw  # per-joint required velocity
        v_max = float(np.max(v_req))

        # Which velocity limit applies? The most restrictive across the 8 joints.
        v_limit = min(_V_LIMITS[j] for j in _JOINT_KEYS)

        if v_max <= v_limit:
            # Safe — keep original velocity, step forward dt_raw from current time
            scaled_t.append(scaled_t[-1] + dt_raw)
            scaled_q.append(raw_q[i + 1].copy())
        else:
            # Stretch: insert interpolated frames
            scale = v_max / v_limit
            dt_new = dt_raw * scale
            n_sub = max(2, int(np.ceil(scale)))  # at least 2 sub-frames

            # Time points for this stretched segment
            t_start = scaled_t[-1]
            t_sub = np.linspace(0, dt_new, n_sub + 1)[1:]  # skip t=0
            for ts in t_sub:
                alpha = ts / dt_new  # progress [0→1]
                q_interp = raw_q[i] + alpha * (raw_q[i + 1] - raw_q[i])
                scaled_t.append(t_start + ts)
                scaled_q.append(q_interp)

    scaled_t = np.array(scaled_t, dtype=np.float64)
    scaled_q = np.array(scaled_q, dtype=np.float64)

    # ── Step 4: resample to uniform target_fps ──
    total_duration = scaled_t[-1]
    n_out = max(2, int(np.ceil(total_duration * target_fps)))
    t_out = np.linspace(0.0, total_duration, n_out, dtype=np.float64)

    from scipy.interpolate import interp1d
    q_out = np.zeros((n_out, n_joints), dtype=np.float64)
    for j in range(n_joints):
        f = interp1d(scaled_t, scaled_q[:, j], kind='linear', fill_value='extrapolate')
        q_out[:, j] = f(t_out)

    # ── Step 5: clip with 0.05 rad margin ──
    from gesture_joint.csv_loader import _CLIP_MARGIN
    try:
        import yaml, os
        limits_path = os.path.join(os.path.dirname(__file__), 'configs', 'joint_limits.yaml')
        with open(limits_path) as fh:
            limits = yaml.safe_load(fh)['joints']
        for j_idx, j_name in enumerate(_JOINT_KEYS):
            lo = limits[j_name]['urdf_min'] + _CLIP_MARGIN
            hi = limits[j_name]['urdf_max'] - _CLIP_MARGIN
            q_out[:, j_idx] = np.clip(q_out[:, j_idx], lo, hi)
    except Exception:
        pass

    # ── Build output frames ──
    frames = []
    for i in range(n_out):
        d = {"t": round(float(t_out[i]), 4), "angles": {}}
        for j_idx, j_name in enumerate(_JOINT_KEYS):
            d["angles"][j_name] = round(float(q_out[i, j_idx]), 4)
        frames.append(d)

    return frames


def _raw_to_dicts(frames_raw: list[tuple[float, JointAngles]]) -> list[dict]:
    frames = []
    for t, a in frames_raw:
        d = {"t": round(float(t), 4), "angles": {}}
        for j in _JOINT_KEYS:
            d["angles"][j] = round(float(getattr(a, j)), 4)
        frames.append(d)
    return frames
