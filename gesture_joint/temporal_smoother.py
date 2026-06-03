"""Temporal per-axis EMA smoothing for MediaPipe landmarks.

Applies heavier smoothing to Z-axis (depth) than X/Y to reduce monocular depth noise.
Sits between PoseEstimator and HybridJointMapper in the pipeline.
"""
from __future__ import annotations
import yaml
import numpy as np
from .pose_estimator import PoseResult


class TemporalLandmarkSmoother:
    """EMA smoother with separate alpha per axis (X/Y vs Z).

    alpha_xy: EMA alpha for X and Y (higher = more responsive)
    alpha_z:  EMA alpha for Z (lower = more smoothing)
    warm_frames: initial frames passed through raw (no smoothing)
    """

    def __init__(self, alpha_xy: float = 0.8, alpha_z: float = 0.3,
                 warm_frames: int = 3):
        self._alpha_xy    = alpha_xy
        self._alpha_z     = alpha_z
        self._warm_frames = warm_frames
        self._state: dict[int, np.ndarray] = {}
        self._frame_count = 0
        self._last_pose: PoseResult | None = None

    @classmethod
    def from_config(cls, params_path: str) -> 'TemporalLandmarkSmoother':
        with open(params_path, encoding='utf-8') as f:
            params = yaml.safe_load(f)
        ts = params.get('temporal_smoother', {})
        return cls(
            alpha_xy    = ts.get('alpha_xy',    0.8),
            alpha_z     = ts.get('alpha_z',     0.3),
            warm_frames = ts.get('warm_frames', 3),
        )

    def update(self, pose: PoseResult, timestamp: float) -> PoseResult:
        """Smooth Z-axis of landmarks. Returns new PoseResult."""
        if not pose.valid:
            if self._last_pose is not None:
                return self._last_pose
            return pose

        if self._frame_count < self._warm_frames:
            for lm_id, pos in pose.landmarks.items():
                self._state[lm_id] = pos.astype(np.float64)
            self._frame_count += 1
            result = PoseResult(valid=True,
                                landmarks={k: v.copy() for k, v in pose.landmarks.items()},
                                visibility=dict(pose.visibility))
            self._last_pose = result
            return result

        smoothed = {}
        for lm_id, raw in pose.landmarks.items():
            raw64 = raw.astype(np.float64)
            if lm_id not in self._state:
                self._state[lm_id] = raw64.copy()
                smoothed[lm_id] = raw64.astype(np.float32)
            else:
                prev = self._state[lm_id]
                s = np.empty(3, dtype=np.float64)
                s[0] = self._alpha_xy * raw64[0] + (1 - self._alpha_xy) * prev[0]
                s[1] = self._alpha_xy * raw64[1] + (1 - self._alpha_xy) * prev[1]
                s[2] = self._alpha_z  * raw64[2] + (1 - self._alpha_z)  * prev[2]
                self._state[lm_id] = s
                smoothed[lm_id] = s.astype(np.float32)

        self._frame_count += 1
        result = PoseResult(valid=True,
                            landmarks=smoothed,
                            visibility=dict(pose.visibility))
        self._last_pose = result
        return result
