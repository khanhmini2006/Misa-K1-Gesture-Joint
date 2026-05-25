"""MediaPipe world landmarks → K1 Geek joint angles.

Algorithm: Kalidokit geometric decomposition
  1. Extract upper_arm = elbow - shoulder, forearm = wrist - elbow
  2. Normalize vectors (removes body proportion distortion)
  3. Decompose using atan2 in K1 joint axis convention
  4. Clip to safe limits from URDF

MediaPipe world frame (verified from real K1 camera data):
  X+: person's LEFT (left_shoulder.x > 0, right_shoulder.x < 0)
  Y:  DOWN (shoulder.y ≈ -0.39, head most negative ≈ -0.50)
  Z+: toward camera

K1 shoulder joint conventions (from MuJoCo FK analysis):
  shoulder_roll = 0    → arm horizontal (T-pose, SDK HOME)
  shoulder_roll = -90° → arm pointing DOWN (left arm natural hanging)
  shoulder_roll = +90° → arm pointing DOWN (right arm natural hanging)
  shoulder_pitch = 0   → no forward/backward
  shoulder_pitch > 0   → arm toward camera (forward swing)
"""
from __future__ import annotations
import math
from dataclasses import dataclass

import numpy as np
import yaml
from mediapipe.tasks.python.vision import PoseLandmark as LM

from .pose_estimator import PoseResult


@dataclass
class JointAngles:
    l_shoulder_pitch: float = 0.0
    l_shoulder_roll:  float = -1.570   # HOME: arms down
    l_elbow_pitch:    float = 0.0
    l_elbow_yaw:      float = 0.0      # forearm rotation (now computed)
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570   # HOME: arms down (mirror)
    r_elbow_pitch:    float = 0.0
    r_elbow_yaw:      float = 0.0      # forearm rotation (now computed)
    valid:            bool  = False


class JointMapper:
    """Map MediaPipe landmarks → K1 JointAngles (8 DOF)."""

    def __init__(self, limits: dict, params: dict):
        self._lim = limits['joints']
        ey_cfg = params.get('elbow_yaw', {})
        self._elbow_yaw_base_gain = ey_cfg.get('base_gain', ey_cfg.get('gain', 0.3))
        self._elbow_yaw_min_gain  = ey_cfg.get('min_gain', 0.05)

    @classmethod
    def from_config(cls, limits_path: str, params_path: str) -> 'JointMapper':
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        with open(params_path) as f:
            params = yaml.safe_load(f)
        return cls(limits, params)

    def compute(self, pose: PoseResult) -> JointAngles:
        if not pose.valid:
            return JointAngles(valid=False)
        lm = pose.landmarks
        vis = pose.visibility
        try:
            l_sp, l_sr, l_ep, l_ey = self._arm_angles(
                lm[int(LM.LEFT_SHOULDER)], lm[int(LM.LEFT_ELBOW)],
                lm[int(LM.LEFT_WRIST)], side='left',
                elbow_vis=vis.get(int(LM.LEFT_ELBOW),  1.0),
                wrist_vis=vis.get(int(LM.LEFT_WRIST),  1.0))
            r_sp, r_sr, r_ep, r_ey = self._arm_angles(
                lm[int(LM.RIGHT_SHOULDER)], lm[int(LM.RIGHT_ELBOW)],
                lm[int(LM.RIGHT_WRIST)], side='right',
                elbow_vis=vis.get(int(LM.RIGHT_ELBOW), 1.0),
                wrist_vis=vis.get(int(LM.RIGHT_WRIST), 1.0))
        except KeyError:
            return JointAngles(valid=False)

        return JointAngles(
            l_shoulder_pitch=l_sp, l_shoulder_roll=l_sr,
            l_elbow_pitch=l_ep,    l_elbow_yaw=l_ey,
            r_shoulder_pitch=r_sp, r_shoulder_roll=r_sr,
            r_elbow_pitch=r_ep,    r_elbow_yaw=r_ey, valid=True,
        )

    def _arm_angles(self, shoulder: np.ndarray, elbow: np.ndarray,
                     wrist: np.ndarray, side: str,
                     elbow_vis: float = 1.0,
                     wrist_vis: float = 1.0) -> tuple[float, float, float, float]:
        """Returns (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw)."""
        upper_arm = elbow - shoulder
        forearm   = wrist - elbow

        n_ua = np.linalg.norm(upper_arm)
        n_fa = np.linalg.norm(forearm)
        if n_ua < 1e-6 or n_fa < 1e-6:
            home_roll = self._lim[f'{side[0]}_shoulder_roll']['home']
            return 0.0, home_roll, 0.0, 0.0

        ua_n = upper_arm / n_ua
        fa_n = forearm   / n_fa

        # Shoulder Roll
        if side == 'left':
            shoulder_roll = math.atan2(ua_n[0], ua_n[1]) - math.pi / 2
        else:
            shoulder_roll = math.pi / 2 - math.atan2(-ua_n[0], ua_n[1])

        # Shoulder Pitch (fixed singularity: use sqrt(x²+y²) as denominator)
        xy_mag = math.sqrt(ua_n[0]**2 + ua_n[1]**2)
        shoulder_pitch = math.atan2(ua_n[2], max(xy_mag, 1e-4))

        # Elbow Pitch: bend angle between upper arm and forearm
        cos_angle = float(np.clip(np.dot(ua_n, fa_n), -1.0, 1.0))
        elbow_pitch = math.acos(cos_angle)

        # Elbow Yaw: forearm rotation around upper arm axis (pronation/supination)
        # Algorithm: project forearm onto plane perpendicular to upper arm,
        # then measure signed angle from a reference direction (Z toward camera).
        #
        # fa_perp = forearm component perpendicular to upper arm
        fa_perp = fa_n - np.dot(fa_n, ua_n) * ua_n
        n_perp  = np.linalg.norm(fa_perp)

        if n_perp > 0.05:   # enough perpendicular component to estimate yaw
            fa_perp_n = fa_perp / n_perp

            # Reference: Z axis (toward camera in MP frame) projected onto perp plane
            z_ref  = np.array([0.0, 0.0, 1.0])
            z_proj = z_ref - np.dot(z_ref, ua_n) * ua_n
            n_zp   = np.linalg.norm(z_proj)

            if n_zp > 0.05:
                z_proj_n = z_proj / n_zp
                cos_ey   = float(np.clip(np.dot(z_proj_n, fa_perp_n), -1.0, 1.0))
                cross    = np.cross(z_proj_n, fa_perp_n)
                sign     = float(np.sign(np.dot(cross, ua_n)))
                elbow_yaw = math.acos(cos_ey) * (sign if sign != 0 else 1.0)
            else:
                elbow_yaw = 0.0
        else:
            elbow_yaw = 0.0   # arm nearly straight — yaw undefined, keep 0

        shoulder_pitch = self._clip(shoulder_pitch, f'{side[0]}_shoulder_pitch')
        shoulder_roll  = self._clip(shoulder_roll,  f'{side[0]}_shoulder_roll')
        elbow_pitch    = self._clip(elbow_pitch,    f'{side[0]}_elbow_pitch')
        # Product formula: gain suppresses aggressively when EITHER landmark is uncertain.
        # vis=1.0 both → full base_gain; vis=0.5 both → 0.25×base_gain (intentional).
        # Use geometric mean instead if linear scaling is preferred.
        elbow_vis      = max(0.0, min(elbow_vis, 1.0))
        wrist_vis      = max(0.0, min(wrist_vis, 1.0))
        adaptive_gain  = max(self._elbow_yaw_min_gain,
                             self._elbow_yaw_base_gain * elbow_vis * wrist_vis)
        elbow_yaw      = self._clip(elbow_yaw * adaptive_gain, f'{side[0]}_elbow_yaw')
        return shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw

    def _clip(self, val: float, joint_key: str) -> float:
        j = self._lim.get(joint_key, {})
        if 'fixed' in j:
            return float(j['fixed'])
        lo = j.get('safe_min', -math.pi)
        hi = j.get('safe_max',  math.pi)
        return float(np.clip(val, lo, hi))
