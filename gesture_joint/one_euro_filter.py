"""OneEuro adaptive low-pass filter cho joint angles.

Ưu điểm so với EMA:
  - Đứng yên: cutoff thấp → smooth mạnh (loại noise MediaPipe)
  - Di chuyển nhanh: cutoff tăng → lag thấp (phản ứng nhanh)

Paper: Casiez et al., "1€ Filter: A Simple Speed-based Low-pass Filter"
"""
from __future__ import annotations
import math
import numpy as np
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
    """OneEuro filter với velocity extrapolation và HOME blend khi mất track.

    Khi pose invalid:
      Phase 1 [0, home_timeout_s):         extrapolate theo velocity với decay
      Phase 2 [timeout, timeout+blend_dur): lerp về HOME
      Phase 3 [timeout+blend_dur, ...):    giữ HOME
    """

    _FIELDS = [
        'l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow_pitch', 'l_elbow_yaw',
        'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow_pitch', 'r_elbow_yaw',
    ]

    _SAFE_LIMITS = {
        'l_shoulder_pitch': (-1.570, +1.220),
        'l_shoulder_roll':  (-1.570, +1.570),
        'l_elbow_pitch':    (0.000,  +2.000),
        'l_elbow_yaw':      (-1.500,  0.000),
        'r_shoulder_pitch': (-1.570, +1.220),
        'r_shoulder_roll':  (-1.570, +1.570),
        'r_elbow_pitch':    (0.000,  +2.000),
        'r_elbow_yaw':      (0.000,  +1.500),
    }

    def __init__(self, min_cutoff: float = 0.8, beta: float = 0.05,
                 d_cutoff: float = 1.0, home_timeout_s: float = 2.0,
                 home_blend_duration_s: float = 0.5,
                 max_velocity_rad_s: float = 2.0,
                 velocity_decay: float = 0.3,
                 home_pull: float = 0.5,
                 safe_limits: dict | None = None,
                 per_joint: dict | None = None):
        if per_joint:
            self._filters = {}
            for f in self._FIELDS:
                pj = per_joint.get(f, {})
                self._filters[f] = OneEuroFilter(
                    pj.get('min_cutoff', min_cutoff),
                    pj.get('beta', beta),
                    d_cutoff)
        else:
            self._filters = {
                f: OneEuroFilter(min_cutoff, beta, d_cutoff)
                for f in self._FIELDS
            }
        self._last: dict         = dict(_HOME)
        self._last_raw: dict     = dict(_HOME)   # raw (unfiltered) last valid input
        self._last_dx: dict      = {f: 0.0 for f in self._FIELDS}
        self._home_timeout_s     = home_timeout_s
        self._home_blend_dur_s   = home_blend_duration_s
        self._max_vel            = max_velocity_rad_s
        self._vel_decay          = velocity_decay
        self._home_pull          = home_pull
        self._last_valid_time: float | None = None
        self._last_timestamp:  float | None = None
        # Allow overriding the class-level _SAFE_LIMITS (e.g. loaded from config)
        if safe_limits is not None:
            self._safe_limits_inst = safe_limits
        else:
            self._safe_limits_inst = self._SAFE_LIMITS

    @classmethod
    def from_config(cls, limits_path: str, params_path: str) -> 'MultiJointFilter':
        """Load MultiJointFilter from YAML config files."""
        import yaml
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        with open(params_path) as f:
            params = yaml.safe_load(f)

        oe  = params.get('one_euro', {})
        trk = limits.get('tracking', {})

        # Per-joint filter parameters (fall back to legacy flat config)
        oe_default = oe.get('default', {})
        oe_joints  = oe.get('joints', {})
        default_min_cutoff = oe_default.get('min_cutoff', oe.get('min_cutoff', 0.8))
        default_beta       = oe_default.get('beta',       oe.get('beta', 0.05))
        default_d_cutoff   = oe.get('d_cutoff', 1.0)

        # Build safe limits from YAML joints section
        joints = limits.get('joints', {})
        import math
        safe_limits = {}
        field_to_joint = {
            'l_shoulder_pitch': 'l_shoulder_pitch',
            'l_shoulder_roll':  'l_shoulder_roll',
            'l_elbow_pitch':    'l_elbow_pitch',
            'l_elbow_yaw':      'l_elbow_yaw',
            'r_shoulder_pitch': 'r_shoulder_pitch',
            'r_shoulder_roll':  'r_shoulder_roll',
            'r_elbow_pitch':    'r_elbow_pitch',
            'r_elbow_yaw':      'r_elbow_yaw',
        }
        for field, joint_name in field_to_joint.items():
            j = joints.get(joint_name, {})
            lo = j.get('safe_min', -math.pi)
            hi = j.get('safe_max',  math.pi)
            safe_limits[field] = (lo, hi)

        return cls(
            min_cutoff            = default_min_cutoff,
            beta                  = default_beta,
            d_cutoff              = default_d_cutoff,
            per_joint             = oe_joints if oe_joints else None,
            home_timeout_s        = trk.get('home_timeout_s', 2.0),
            home_blend_duration_s = trk.get('blend_duration_s', 0.5),
            max_velocity_rad_s    = trk.get('max_velocity_rad_s', 2.0),
            velocity_decay        = trk.get('velocity_decay', 0.3),
            home_pull             = trk.get('home_pull', 0.5),
            safe_limits           = safe_limits,
        )

    def update(self, angles, timestamp: float):
        """Returns valid JointAngles always."""
        if angles.valid:
            first_frame = self._last_timestamp is None
            dt = max(timestamp - self._last_timestamp, 1e-6) \
                 if not first_frame else None
            self._last_valid_time = timestamp
            result = {}
            for f in self._FIELDS:
                raw_val  = getattr(angles, f)
                v        = self._filters[f].update(raw_val, timestamp)
                # velocity estimated from raw inputs (less lag than filtered diff)
                if dt is not None:
                    self._last_dx[f] = (raw_val - self._last_raw[f]) / dt
                else:
                    self._last_dx[f] = 0.0
                result[f]           = v
                self._last[f]       = v         # extrapolate from filtered position for smoother transitions
                self._last_raw[f]   = raw_val
            self._last_timestamp = timestamp
            return type(angles)(**result, valid=True)

        # Pose invalid
        if self._last_valid_time is None:
            return type(angles)(**_HOME, valid=True)

        elapsed = timestamp - self._last_valid_time
        dt      = max(timestamp - self._last_timestamp, 1e-6) \
                  if self._last_timestamp is not None else 1e-6
        self._last_timestamp = timestamp

        if elapsed < self._home_timeout_s:
            # Phase 1: extrapolate with velocity decay + gentle HOME pull
            result = {}
            for f in self._FIELDS:
                self._last_dx[f] *= (self._vel_decay ** dt)
                # soft spring toward HOME — pulls position back gradually
                self._last_dx[f] -= self._home_pull * (self._last[f] - _HOME[f]) * dt
                self._last_dx[f]  = float(np.clip(self._last_dx[f],
                                                  -self._max_vel, self._max_vel))
                dx_capped         = self._last_dx[f]
                raw               = self._last[f] + dx_capped * dt
                lo, hi            = self._safe_limits_inst.get(f, (-3.14, 3.14))
                clipped           = float(np.clip(raw, lo, hi))
                # absorb velocity at the wall — prevents pinning at limit
                if clipped != raw:
                    self._last_dx[f] = 0.0
                self._last[f]     = clipped
                result[f]         = clipped
            return type(angles)(**result, valid=True)

        elif elapsed < self._home_timeout_s + self._home_blend_dur_s:
            # Phase 2: lerp to HOME
            t_blend = elapsed - self._home_timeout_s
            alpha   = float(np.clip(t_blend / self._home_blend_dur_s, 0.0, 1.0))
            result  = {}
            for f in self._FIELDS:
                result[f]     = self._last[f] * (1.0 - alpha) + _HOME[f] * alpha
                self._last[f] = result[f]
                self._last_dx[f] = 0.0
            return type(angles)(**result, valid=True)

        else:
            # Phase 3: HOME
            self._last    = dict(_HOME)
            self._last_dx = {f: 0.0 for f in self._FIELDS}
            return type(angles)(**_HOME, valid=True)

    def reset(self) -> None:
        for f in self._filters.values():
            f.reset()
        self._last            = dict(_HOME)
        self._last_raw        = dict(_HOME)
        self._last_dx         = {f: 0.0 for f in self._FIELDS}
        self._last_valid_time = None
        self._last_timestamp  = None
