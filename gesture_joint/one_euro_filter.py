"""OneEuro adaptive low-pass filter cho joint angles.

Ưu điểm so với EMA:
  - Đứng yên: cutoff thấp → smooth mạnh (loại noise MediaPipe)
  - Di chuyển nhanh: cutoff tăng → lag thấp (phản ứng nhanh)

Paper: Casiez et al., "1€ Filter: A Simple Speed-based Low-pass Filter"
"""
from __future__ import annotations
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .joint_mapper import JointAngles


class OneEuroFilter:
    """Single-value adaptive low-pass filter."""

    def __init__(self, min_cutoff: float = 0.8, beta: float = 0.01,
                 d_cutoff: float = 1.0):
        self._min_cutoff = min_cutoff
        self._beta       = beta
        self._d_cutoff   = d_cutoff
        self._x:   float | None = None
        self._dx:  float = 0.0
        self._t:   float | None = None

    def update(self, x: float, timestamp: float) -> float:
        if self._t is None:
            self._x = x; self._t = timestamp
            return x

        dt = max(timestamp - self._t, 1e-6)
        self._t = timestamp

        dx_raw = (x - self._x) / dt
        alpha_d = self._alpha(dt, self._d_cutoff)
        self._dx = alpha_d * dx_raw + (1 - alpha_d) * self._dx

        cutoff = self._min_cutoff + self._beta * abs(self._dx)
        alpha  = self._alpha(dt, cutoff)
        self._x = alpha * x + (1 - alpha) * self._x
        return self._x

    def reset(self, value: float | None = None) -> None:
        self._x = value; self._dx = 0.0; self._t = None

    @staticmethod
    def _alpha(dt: float, cutoff: float) -> float:
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)


# HOME angles — tay thả xuống tự nhiên (IDLE khi khởi động service)
_HOME = {
    'l_shoulder_pitch': 0.0,
    'l_shoulder_roll':  -1.570,
    'l_elbow_pitch':    0.0,
    'l_elbow_yaw':      0.0,
    'r_shoulder_pitch': 0.0,
    'r_shoulder_roll':  +1.570,
    'r_elbow_pitch':    0.0,
    'r_elbow_yaw':      0.0,
}


class MultiJointFilter:
    """OneEuro filter cho tất cả 8 active joints trong JointAngles.

    Timeout: nếu pose invalid quá `home_timeout_s` giây liên tiếp,
    trả về HOME (IDLE) thay vì giữ last pose.
    """

    _FIELDS = [
        'l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow_pitch', 'l_elbow_yaw',
        'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow_pitch', 'r_elbow_yaw',
    ]

    def __init__(self, min_cutoff: float = 0.8, beta: float = 0.01,
                 d_cutoff: float = 1.0, home_timeout_s: float = 2.0):
        self._filters = {
            f: OneEuroFilter(min_cutoff, beta, d_cutoff)
            for f in self._FIELDS
        }
        self._last: dict = dict(_HOME)
        self._home_timeout_s  = home_timeout_s
        self._last_valid_time: float | None = None  # timestamp của pose valid cuối

    def update(self, angles, timestamp: float):
        """Smooth JointAngles. Returns valid JointAngles always.

        - Pose valid   → filter + cập nhật last
        - Pose invalid < timeout → giữ last pose
        - Pose invalid ≥ timeout → về HOME (IDLE)
        """
        if angles.valid:
            self._last_valid_time = timestamp
            result = {}
            for f in self._FIELDS:
                v = self._filters[f].update(getattr(angles, f), timestamp)
                result[f] = v
                self._last[f] = v
            return type(angles)(**result, valid=True)

        # Pose invalid — kiểm tra timeout
        if self._last_valid_time is None:
            # Chưa từng có pose valid → HOME ngay
            return type(angles)(**_HOME, valid=True)

        elapsed = timestamp - self._last_valid_time
        if elapsed >= self._home_timeout_s:
            # Mất track quá lâu → về HOME
            return type(angles)(**_HOME, valid=True)

        # Chưa timeout → giữ last pose
        return type(angles)(**{f: self._last[f] for f in self._FIELDS}, valid=True)

    def reset(self) -> None:
        for f in self._filters.values():
            f.reset()
        self._last = dict(_HOME)
        self._last_valid_time = None
