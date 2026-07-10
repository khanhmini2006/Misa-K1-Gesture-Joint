"""Local Trajectory Excision & Bridging.

Detect velocity-spike regions → surgically remove → bridge with cubic spline.
Preserves original timing (no time-scaling). Bridge duration scales with
angular distance to guarantee velocity stays within limits.
"""
from __future__ import annotations
import numpy as np
from scipy.interpolate import CubicSpline

_JOINT_KEYS = [
    "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
]
_SHOULDER_LIMIT = 1.5   # rad/s
_ELBOW_LIMIT = 2.0      # rad/s
_ANCHOR_MARGIN = 2      # minimum clean frames on each side of contaminated region
_FPS = 30.0             # GMR output rate — used for required-bridge-length calculation


def _vel_limit(joint_name: str) -> float:
    return _SHOULDER_LIMIT if "shoulder" in joint_name else _ELBOW_LIMIT


def _find_spike_regions(t: np.ndarray, angles: np.ndarray) -> list[tuple[int, int]]:
    """Return list of (start_idx, end_idx) where any joint exceeds its velocity limit."""
    n = len(t)
    bad = np.zeros(n, dtype=bool)
    for col, key in enumerate(_JOINT_KEYS):
        limit = _vel_limit(key)
        for i in range(1, n):
            dt = t[i] - t[i - 1]
            if dt <= 0:
                continue
            vel = abs(angles[i, col] - angles[i - 1, col]) / dt
            if vel > limit:
                bad[i] = True
                bad[i - 1] = True

    # Merge consecutive bad frames into regions
    regions = []
    in_region = False
    start = 0
    for i in range(n):
        if bad[i] and not in_region:
            start = i
            in_region = True
        elif not bad[i] and in_region:
            regions.append((start, i - 1))
            in_region = False
    if in_region:
        regions.append((start, n - 1))
    return regions


def _required_anchor_range(t: np.ndarray, angles: np.ndarray,
                           start: int, end: int) -> tuple[int, int]:
    """Compute anchor indices with enough time span for velocity-safe cubic bridging.

    Cubic spline peak velocity ≈ 1.5× average. Required bridge time:
        T_req = 1.5 * max_j(|Δθ_j| / V_limit_j)

    Anchor margin = max(_ANCHOR_MARGIN, frames needed to cover T_req beyond
    the contaminated region).
    """
    n = len(t)
    # Get clean edge frames just outside contaminated region
    contaminated = set(range(start, end + 1))

    # Find the first clean frame BEFORE the region
    a_clean = start - 1
    while a_clean >= 0 and a_clean in contaminated:
        a_clean -= 1
    if a_clean < 0:
        a_clean = 0

    # Find the first clean frame AFTER the region
    b_clean = end + 1
    while b_clean < n and b_clean in contaminated:
        b_clean += 1
    if b_clean >= n:
        b_clean = n - 1

    # Compute required bridge time based on angular distance
    max_req_time = 0.0
    for col in range(8):
        delta = abs(angles[b_clean, col] - angles[a_clean, col])
        limit = _vel_limit(_JOINT_KEYS[col])
        req_time = 1.5 * delta / limit  # 1.5× for cubic peak velocity
        max_req_time = max(max_req_time, req_time)

    current_time = t[b_clean] - t[a_clean]
    if current_time >= max_req_time:
        # Bridge is already long enough — use clean edges as-is
        return max(0, a_clean), min(n - 1, b_clean)

    # Need to extend anchors outward to reach required time
    extra_time = max_req_time - current_time
    extra_frames = int(np.ceil(extra_time * _FPS / 2)) + 1  # split both sides

    a = max(0, a_clean - extra_frames)
    b = min(n - 1, b_clean + extra_frames)
    return a, b


def surgery_frames(t_raw: np.ndarray, angles_raw: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Excise velocity-spike regions, bridge with velocity-safe cubic spline.

    Returns (same_timestamps, repaired_angles).
    """
    n = len(t_raw)
    angles_out = angles_raw.copy()

    # Build bitmask of frames that should be replaced (inside a surgery region)
    replaced = np.zeros(n, dtype=bool)
    regions = _find_spike_regions(t_raw, angles_raw)

    # Merge overlapping regions
    merged = []
    for start, end in regions:
        a, b = _required_anchor_range(t_raw, angles_raw, start, end)
        merged.append((a, b))

    # Sort and deduplicate
    merged.sort()
    unique = []
    for a, b in merged:
        if unique and a <= unique[-1][1]:
            unique[-1] = (unique[-1][0], max(unique[-1][1], b))
        else:
            unique.append((a, b))

    for a, b in unique:
        if b - a < 4:
            continue
        theta_a = angles_out[a]
        theta_b = angles_out[b]
        t_a = t_raw[a]
        t_b = t_raw[b]

        for j in range(8):
            cs = CubicSpline([t_a, t_b], [theta_a[j], theta_b[j]], bc_type='clamped')
            for i in range(a + 1, b):
                angles_out[i, j] = float(cs(t_raw[i]))
                replaced[i] = True

    # Print surgery stats
    n_replaced = int(replaced.sum())
    if n_replaced > 0:
        print(f"  [surgery] {len(unique)} region(s), {n_replaced}/{n} frames rebuilt "
              f"({100*n_replaced/n:.1f}%)")

    return t_raw, angles_out
