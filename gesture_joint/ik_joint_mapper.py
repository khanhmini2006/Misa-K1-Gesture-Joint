"""IK-based joint mapper: MediaPipe wrist position → K1 joint angles.

Replaces geometric atan2 decomposition with ikpy IK solver for shoulder joints.
Pipeline:
  1. Extract wrist world position relative to shoulder (MediaPipe)
  2. Scale human arm length → robot arm length
  3. Solve IK for left/right arm chains → shoulder_pitch, shoulder_roll
  4. Compute elbow_pitch geometrically (angle between upper arm and forearm)
  5. Compute elbow_yaw from forearm vector (geometric, same as before)
  6. Clip to safe limits

K1 arm chain (URDF, left):
  Trunk → [Shoulder_Pitch Y] → Left_Arm_1
        → [Shoulder_Roll  X] → Left_Arm_2
        → [Elbow_Pitch    Y] → Left_Arm_3  ← rotates around Y (arm axis), no bend!
        → [Elbow_Yaw      Z] → left_hand_link

NOTE: Left_Elbow_Pitch rotates around Y axis which is the arm extension direction.
This means Elbow_Pitch does NOT change wrist position in 3D space — it only spins
the forearm (like pronation/supination). Therefore IK cannot solve elbow_pitch,
and we compute it geometrically as acos(dot(upper_arm_n, forearm_n)).

MediaPipe world frame:
  X+: person LEFT, Y+: UP, Z+: toward camera

URDF robot frame (relative to shoulder):
  X+: forward (camera direction)
  Y+: arm lateral (person left for left arm, person right for right arm)
  Z+: UP

Frame conversion (same for both arms):
  urdf_X = mp_Z   (forward = forward)
  urdf_Y = mp_X   (person-left = arm lateral; works for both arms due to URDF symmetry)
  urdf_Z = -mp_Y  (up = -down)

IK target in chain (Trunk) frame = shoulder_offset + wrist_rel_robot
"""
from __future__ import annotations
import logging
import math

import numpy as np

_logger = logging.getLogger(__name__)
import yaml
import ikpy.chain
from mediapipe.tasks.python.vision import PoseLandmark as LM

from .joint_mapper import JointAngles
from .pose_estimator import PoseResult

_ACTIVE = [False, True, True, True, False]

_PITCH_IDX = 1
_ROLL_IDX  = 2


class IKJointMapper:
    """Map MediaPipe landmarks → K1 JointAngles via IK solver."""

    _ARM_LEN_ALPHA = 0.05
    _ARM_LEN_MIN   = 0.35   # m
    _ARM_LEN_MAX   = 0.80   # m
    _ARM_LEN_INIT  = 0.55   # m

    # Rest-pose estimation: EMA từ N frame đầu
    _REST_ALPHA  = 0.1    # hội tụ nhanh hơn arm_len (~10 frames = 1s)
    _REST_FRAMES = 30     # sau 30 frames coi rest đã hội tụ

    def __init__(self, limits: dict, urdf_path: str,
                 elbow_yaw_gain: float = 0.3):
        self._lim = limits['joints']
        self._elbow_yaw_gain = elbow_yaw_gain

        try:
            self._chain_l = ikpy.chain.Chain.from_urdf_file(
                urdf_path,
                base_elements=["Trunk", "ALeft_Shoulder_Pitch", "Left_Arm_1"],
                base_element_type="link",
                active_links_mask=_ACTIVE,
            )
            self._chain_r = ikpy.chain.Chain.from_urdf_file(
                urdf_path,
                base_elements=["Trunk", "ARight_Shoulder_Pitch", "Right_Arm_1"],
                base_element_type="link",
                active_links_mask=_ACTIVE,
            )
        except Exception as e:
            raise RuntimeError(f"[IKJointMapper] Failed to load URDF '{urdf_path}': {e}") from e

        # Get shoulder positions in chain frame (constant, computed at T-pose)
        fk_zero_l = self._chain_l.forward_kinematics(
            np.zeros(len(self._chain_l.links)), full_kinematics=True)
        fk_zero_r = self._chain_r.forward_kinematics(
            np.zeros(len(self._chain_r.links)), full_kinematics=True)
        # shoulder_ROLL joint (index 2) là pivot thực — dùng làm IK origin
        self._shoulder_l = fk_zero_l[2][:3, 3].copy()
        self._shoulder_r = fk_zero_r[2][:3, 3].copy()

        # Robot arm length từ shoulder_ROLL (index 2) đến wrist (index 4)
        self._robot_arm_length = np.linalg.norm(
            fk_zero_l[4][:3, 3] - fk_zero_l[2][:3, 3])

        # EMA state cho dynamic arm length — per arm
        self._arm_len_l: float = self._ARM_LEN_INIT
        self._arm_len_r: float = self._ARM_LEN_INIT

        # Rest-pose state — EMA của wrist_rel_mp khi người đứng tự nhiên
        self._rest_l: np.ndarray | None = None   # [x, y, z] trong MP frame
        self._rest_r: np.ndarray | None = None
        self._rest_frame_l: int = 0
        self._rest_frame_r: int = 0

        # Warm-start: lưu solution trước để tránh IK nhảy lung tung
        self._prev_l = np.zeros(len(self._chain_l.links))
        self._prev_r = np.zeros(len(self._chain_r.links))

    @classmethod
    def from_config(cls, limits_path: str, urdf_path: str,
                    elbow_yaw_gain: float = 0.3) -> 'IKJointMapper':
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        return cls(limits, urdf_path, elbow_yaw_gain=elbow_yaw_gain)

    def compute(self, pose: PoseResult) -> JointAngles:
        if not pose.valid:
            return JointAngles(valid=False)
        lm = pose.landmarks
        try:
            l_sp, l_sr, l_ep, l_ey = self._solve_arm(
                lm[int(LM.LEFT_SHOULDER)], lm[int(LM.LEFT_ELBOW)],
                lm[int(LM.LEFT_WRIST)], self._chain_l, self._shoulder_l, 'left')
            r_sp, r_sr, r_ep, r_ey = self._solve_arm(
                lm[int(LM.RIGHT_SHOULDER)], lm[int(LM.RIGHT_ELBOW)],
                lm[int(LM.RIGHT_WRIST)], self._chain_r, self._shoulder_r, 'right')
        except Exception as e:
            _logger.warning("[IKJointMapper] compute() failed: %s", e)
            return JointAngles(valid=False)

        return JointAngles(
            l_shoulder_pitch=l_sp, l_shoulder_roll=l_sr,
            l_elbow_pitch=l_ep,    l_elbow_yaw=l_ey,
            r_shoulder_pitch=r_sp, r_shoulder_roll=r_sr,
            r_elbow_pitch=r_ep,    r_elbow_yaw=r_ey,
            valid=True,
        )

    def _update_rest(self, wrist_rel_mp: np.ndarray, side: str) -> np.ndarray:
        """EMA rest-pose estimation. Returns delta wrist_rel từ rest."""
        if side == 'left':
            if self._rest_l is None:
                self._rest_l = wrist_rel_mp.copy()
            elif self._rest_frame_l < self._REST_FRAMES:
                self._rest_l = (self._REST_ALPHA * wrist_rel_mp +
                                (1 - self._REST_ALPHA) * self._rest_l)
            self._rest_frame_l += 1
            return wrist_rel_mp - self._rest_l
        else:
            if self._rest_r is None:
                self._rest_r = wrist_rel_mp.copy()
            elif self._rest_frame_r < self._REST_FRAMES:
                self._rest_r = (self._REST_ALPHA * wrist_rel_mp +
                                (1 - self._REST_ALPHA) * self._rest_r)
            self._rest_frame_r += 1
            return wrist_rel_mp - self._rest_r

    def reset_rest(self) -> None:
        """Reset rest-pose (dùng khi người thay đổi tư thế ban đầu)."""
        self._rest_l = None
        self._rest_r = None
        self._rest_frame_l = 0
        self._rest_frame_r = 0

    def _solve_arm(self, shoulder: np.ndarray, elbow: np.ndarray,
                   wrist: np.ndarray, chain: ikpy.chain.Chain,
                   shoulder_offset: np.ndarray,
                   side: str) -> tuple[float, float, float, float]:
        scale = self._update_arm_length(shoulder, elbow, wrist, side)
        wrist_rel_mp = wrist - shoulder

        # Tính delta từ rest pose — loại bỏ offset tư thế đứng tự nhiên
        delta_mp = self._update_rest(wrist_rel_mp, side)

        # Delta MP frame → URDF robot frame:
        #   urdf_X = mp_Z  (forward/depth)
        #   urdf_Y = mp_X  (arm lateral)
        #   urdf_Z = mp_Y  (up/down)
        delta_robot = np.array([
             delta_mp[2],   # mp_Z → urdf_X
             delta_mp[0],   # mp_X → urdf_Y
             delta_mp[1],   # mp_Y → urdf_Z
        ])

        # IK target = robot rest position + scaled delta
        # Robot rest = shoulder_offset + wrist_at_robot_home (arms hanging down)
        # wrist_at_robot_home trong chain frame = fk(home_angles)[:3,3]
        # Simplified: dùng shoulder_offset + [0, 0, -robot_arm_length] (tay xuống)
        robot_rest = shoulder_offset + np.array([0.0, 0.0, -self._robot_arm_length])
        ik_target_pos = robot_rest + delta_robot * scale

        target_matrix = np.eye(4)
        target_matrix[:3, 3] = ik_target_pos

        prev = self._prev_l if side == 'left' else self._prev_r
        ik_angles = chain.inverse_kinematics_frame(
            target_matrix,
            initial_position=prev,
            orientation_mode=None,
        )

        MAX_JUMP = 1.0  # rad — nếu solution nhảy quá 1 rad thì không dùng warm-start
        if np.max(np.abs(ik_angles - prev)) > MAX_JUMP:
            # Diverged — reset warm-start
            reset = np.zeros(len(ik_angles))
            if side == 'left':
                self._prev_l = reset
            else:
                self._prev_r = reset
        else:
            if side == 'left':
                self._prev_l = ik_angles
            else:
                self._prev_r = ik_angles

        shoulder_pitch = float(ik_angles[_PITCH_IDX])
        shoulder_roll  = float(ik_angles[_ROLL_IDX])

        # Elbow pitch: geometric angle between upper arm and forearm vectors
        # (IK cannot solve this since elbow_pitch rotates around arm axis = no wrist movement)
        upper_arm = elbow - shoulder
        forearm   = wrist - elbow
        n_ua = np.linalg.norm(upper_arm)
        n_fa = np.linalg.norm(forearm)
        if n_ua < 1e-6 or n_fa < 1e-6:
            elbow_pitch = 0.0
        else:
            ua_n = upper_arm / n_ua
            fa_n = forearm / n_fa
            cos_angle = float(np.clip(np.dot(ua_n, fa_n), -1.0, 1.0))
            elbow_pitch = math.acos(cos_angle)

        elbow_yaw = self._compute_elbow_yaw(shoulder, elbow, wrist)

        shoulder_pitch = self._clip(shoulder_pitch, f'{side[0]}_shoulder_pitch')
        shoulder_roll  = self._clip(shoulder_roll,  f'{side[0]}_shoulder_roll')
        elbow_pitch    = self._clip(elbow_pitch,    f'{side[0]}_elbow_pitch')
        elbow_yaw      = self._clip(elbow_yaw * self._elbow_yaw_gain, f'{side[0]}_elbow_yaw')
        return shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw

    def _update_arm_length(self, shoulder: np.ndarray, elbow: np.ndarray,
                            wrist: np.ndarray, side: str) -> float:
        """Tính dynamic arm length từ landmarks, EMA smooth. Returns scale factor."""
        raw = (np.linalg.norm(elbow - shoulder) +
               np.linalg.norm(wrist - elbow))
        clamped = float(np.clip(raw, self._ARM_LEN_MIN, self._ARM_LEN_MAX))
        if side == 'left':
            self._arm_len_l = (self._ARM_LEN_ALPHA * clamped +
                               (1 - self._ARM_LEN_ALPHA) * self._arm_len_l)
            return self._robot_arm_length / self._arm_len_l
        else:
            self._arm_len_r = (self._ARM_LEN_ALPHA * clamped +
                               (1 - self._ARM_LEN_ALPHA) * self._arm_len_r)
            return self._robot_arm_length / self._arm_len_r

    def _compute_elbow_yaw(self, shoulder: np.ndarray, elbow: np.ndarray,
                            wrist: np.ndarray) -> float:
        upper_arm = elbow - shoulder
        forearm   = wrist - elbow
        n_ua = np.linalg.norm(upper_arm)
        n_fa = np.linalg.norm(forearm)
        if n_ua < 1e-6 or n_fa < 1e-6:
            return 0.0
        ua_n = upper_arm / n_ua
        fa_n = forearm / n_fa
        fa_perp = fa_n - np.dot(fa_n, ua_n) * ua_n
        n_perp = np.linalg.norm(fa_perp)
        if n_perp < 0.05:
            return 0.0
        fa_perp_n = fa_perp / n_perp
        z_ref = np.array([0.0, 0.0, 1.0])
        z_proj = z_ref - np.dot(z_ref, ua_n) * ua_n
        n_zp = np.linalg.norm(z_proj)
        if n_zp < 0.05:
            return 0.0
        z_proj_n = z_proj / n_zp
        cos_ey = float(np.clip(np.dot(z_proj_n, fa_perp_n), -1.0, 1.0))
        cross = np.cross(z_proj_n, fa_perp_n)
        sign = float(np.sign(np.dot(cross, ua_n)))
        return math.acos(cos_ey) * (sign if sign != 0 else 1.0)

    def _clip(self, val: float, joint_key: str) -> float:
        j = self._lim.get(joint_key, {})
        if 'fixed' in j:
            return float(j['fixed'])
        lo = j.get('safe_min', -math.pi)
        hi = j.get('safe_max',  math.pi)
        return float(np.clip(val, lo, hi))
