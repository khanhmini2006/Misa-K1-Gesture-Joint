"""MediaPipe world landmarks → K1 Geek joint angles.

Algorithm: Kalidokit geometric decomposition with body frame
  1. Build body frame R_body from shoulders + hips (compensates body tilt)
  2. Express upper_arm in body frame → shoulder_pitch, shoulder_roll
  3. Elbow Pitch (TWIST): swivel angle from fa⊥ relative to camera Z
  4. Elbow Yaw (HINGE): bend angle acos(ua·fa), signed per side
  5. Clip to safe limits from URDF

MediaPipe world frame (verified from real K1 camera data):
  X+: person's LEFT (left_shoulder.x > 0, right_shoulder.x < 0)
  Y:  DOWN (shoulder.y ≈ -0.39, head most negative ≈ -0.50)
  Z+: toward camera

K1 joint conventions (verified from URDF K1_22dof.urdf):
  Shoulder_Pitch (idx 2/6):  URDF axis Y → SWING forward/backward
  Shoulder_Roll  (idx 3/7):  URDF axis X → SWING elevation
  Elbow_Pitch    (idx 4/8):  URDF axis Y (dọc bắp tay) → TWIST / swivel angle
  Elbow_Yaw      (idx 5/9):  URDF axis Z (vuông góc bắp tay) → HINGE / bend
    LEFT:  [-2.44, 0] inward bend = negative
    RIGHT: [0, +2.44] inward bend = positive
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
        ep_cfg = params.get('elbow_pitch', params.get('elbow_yaw', {}))
        self._elbow_pitch_base_gain = ep_cfg.get('base_gain', ep_cfg.get('gain', 0.3))
        self._elbow_pitch_min_gain  = ep_cfg.get('min_gain', 0.05)
        self._last_l_shoulder_roll = -1.570
        self._last_r_shoulder_roll = +1.570
        bf_cfg = params.get('body_frame', {})
        self._body_alpha = bf_cfg.get('ema_alpha', 0.7)
        self._body_y_ema: np.ndarray | None = None

    @classmethod
    def from_config(cls, limits_path: str, params_path: str) -> 'JointMapper':
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        with open(params_path) as f:
            params = yaml.safe_load(f)
        return cls(limits, params)

    # ------------------------------------------------------------------
    # Body frame
    # ------------------------------------------------------------------

    def _build_body_frame(self, lm: dict) -> np.ndarray:
        """Build 3x3 rotation matrix R_body from torso landmarks.

        Falls back to identity if hip landmarks unavailable.
        Body frame axes (columns):
          X_body → person RIGHT
          Y_body → person UP
          Z_body → person FORWARD (toward camera)
        Usage: v_body = R_body.T @ v_world
        """
        l_shd = lm.get(int(LM.LEFT_SHOULDER))
        r_shd = lm.get(int(LM.RIGHT_SHOULDER))
        l_hip = lm.get(int(LM.LEFT_HIP))
        r_hip = lm.get(int(LM.RIGHT_HIP))

        if l_shd is None or r_shd is None:
            return np.eye(3)

        right_raw = r_shd - l_shd
        n_right = np.linalg.norm(right_raw)
        if n_right < 1e-6:
            return np.eye(3)

        if l_hip is not None and r_hip is not None:
            shd_mid = (l_shd + r_shd) * 0.5
            hip_mid = (l_hip + r_hip) * 0.5
            up_raw = shd_mid - hip_mid
            norm_up = np.linalg.norm(up_raw)
            if norm_up > 1e-6:
                y_body = up_raw / norm_up
            else:
                y_body = np.array([0.0, -1.0, 0.0])
        else:
            y_body = np.array([0.0, -1.0, 0.0])

        # EMA smooth Y_body to reduce jitter from per-frame noise
        if self._body_y_ema is not None:
            y_body = self._body_alpha * y_body + (1.0 - self._body_alpha) * self._body_y_ema
            n_y = np.linalg.norm(y_body)
            if n_y > 1e-6:
                y_body = y_body / n_y
        self._body_y_ema = y_body.copy()

        x_body = right_raw - np.dot(right_raw, y_body) * y_body
        n_x = np.linalg.norm(x_body)
        if n_x < 1e-6:
            return np.eye(3)
        x_body = x_body / n_x

        z_body = np.cross(x_body, y_body)
        n_z = np.linalg.norm(z_body)
        if n_z < 1e-6:
            return np.eye(3)
        z_body = z_body / n_z

        return np.column_stack([x_body, y_body, z_body])

    def compute(self, pose: PoseResult) -> JointAngles:
        if not pose.valid:
            return JointAngles(valid=False)
        lm = pose.landmarks
        vis = pose.visibility

        R_body = self._build_body_frame(lm)

        try:
            l_sp, l_sr, l_ep, l_ey = self._arm_angles(
                lm[int(LM.LEFT_SHOULDER)], lm[int(LM.LEFT_ELBOW)],
                lm[int(LM.LEFT_WRIST)], side='left', R_body=R_body,
                elbow_vis=vis.get(int(LM.LEFT_ELBOW),  1.0),
                wrist_vis=vis.get(int(LM.LEFT_WRIST),  1.0))
            r_sp, r_sr, r_ep, r_ey = self._arm_angles(
                lm[int(LM.RIGHT_SHOULDER)], lm[int(LM.RIGHT_ELBOW)],
                lm[int(LM.RIGHT_WRIST)], side='right', R_body=R_body,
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
                     R_body: np.ndarray,
                     elbow_vis: float = 1.0,
                     wrist_vis: float = 1.0) -> tuple[float, float, float, float]:
        """Returns (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw)."""
        upper_arm = elbow - shoulder
        forearm   = wrist - elbow

        n_ua = np.linalg.norm(upper_arm)
        n_fa = np.linalg.norm(forearm)
        home_roll = self._lim[f'{side[0]}_shoulder_roll']['home']
        last_roll = self._last_l_shoulder_roll if side == 'left' else self._last_r_shoulder_roll
        if n_ua < 1e-6 or n_fa < 1e-6:
            return 0.0, home_roll, 0.0, 0.0

        ua_n = upper_arm / n_ua
        fa_n = forearm   / n_fa
        ua_body = R_body.T @ ua_n

        # Shoulder Roll — elevation in body frame
        xy_mag = math.sqrt(ua_body[0]**2 + ua_body[1]**2)
        if xy_mag < 1e-8:
            shoulder_roll = last_roll
        elif side == 'left':
            x_arg = -float(ua_body[0])
            if x_arg == 0.0:
                x_arg = 0.0
            shoulder_roll = math.atan2(x_arg, -float(ua_body[1])) - math.pi / 2
        else:
            x_arg = float(ua_body[0])
            if x_arg == 0.0:
                x_arg = 0.0
            shoulder_roll = math.pi / 2 - math.atan2(x_arg, -float(ua_body[1]))

        # Shoulder Pitch — forward/backward swing
        # Use camera Z (fixed reference) for pitch direction; body XY for projection
        shoulder_pitch = math.atan2(ua_n[2], max(xy_mag, 1e-4))

        shoulder_pitch = self._clip(shoulder_pitch, f'{side[0]}_shoulder_pitch')
        shoulder_roll  = self._clip(shoulder_roll,  f'{side[0]}_shoulder_roll')

        if side == 'left':
            self._last_l_shoulder_roll = shoulder_roll
        else:
            self._last_r_shoulder_roll = shoulder_roll

        # Elbow Pitch — TWIST (swivel angle, elbow plane orientation).
        # SDK idx 4/8, URDF axis Y (dọc bắp tay). Range [-2.27, +2.27].
        # Computed as signed angle of fa⊥ relative to camera Z reference
        # projected onto the plane perpendicular to upper arm.
        fa_perp = fa_n - np.dot(fa_n, ua_n) * ua_n
        n_perp  = np.linalg.norm(fa_perp)

        if n_perp > 0.05:
            fa_perp_n = fa_perp / n_perp
            z_ref  = np.array([0.0, 0.0, 1.0])
            z_proj = z_ref - np.dot(z_ref, ua_n) * ua_n
            n_zp   = np.linalg.norm(z_proj)

            if n_zp > 0.05:
                z_proj_n = z_proj / n_zp
                cos_sw   = float(np.clip(np.dot(z_proj_n, fa_perp_n), -1.0, 1.0))
                cross    = np.cross(z_proj_n, fa_perp_n)
                sign     = float(np.sign(np.dot(cross, ua_n)))
                swivel   = math.acos(cos_sw) * (sign if sign != 0 else 1.0)
            else:
                swivel = 0.0
        else:
            swivel = 0.0

        elbow_vis      = max(0.0, min(elbow_vis, 1.0))
        wrist_vis      = max(0.0, min(wrist_vis, 1.0))
        adaptive_gain  = max(self._elbow_pitch_min_gain,
                             self._elbow_pitch_base_gain * elbow_vis * wrist_vis)
        # LEFT arm TWIST direction is opposite to cross-product natural sign.
        # (RIGHT arm verified correct against vision with natural sign.)
        if side == 'left':
            swivel = -swivel
        elbow_pitch = self._clip(swivel * adaptive_gain, f'{side[0]}_elbow_pitch')

        # Elbow Yaw — HINGE (forearm flexion/extension).
        # SDK idx 5/9, URDF axis Z (vuông góc bắp tay).
        # LEFT:  [-2.44, 0] inward bend = negative.
        # RIGHT: [0, +2.44] inward bend = positive.
        cos_angle = float(np.clip(np.dot(ua_n, fa_n), -1.0, 1.0))
        bend = math.acos(cos_angle)
        if side == 'left':
            elbow_yaw = -bend
        else:
            elbow_yaw = +bend
        elbow_yaw = self._clip(elbow_yaw, f'{side[0]}_elbow_yaw')

        return shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw

    def _clip(self, val: float, joint_key: str) -> float:
        j = self._lim.get(joint_key, {})
        if 'fixed' in j:
            return float(j['fixed'])
        lo = j.get('safe_min', -math.pi)
        hi = j.get('safe_max',  math.pi)
        return float(np.clip(val, lo, hi))
