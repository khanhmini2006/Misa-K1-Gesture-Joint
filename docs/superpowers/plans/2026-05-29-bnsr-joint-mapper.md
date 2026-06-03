# BNSR Joint Mapper Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace geometric atan2 mapper và IK mapper bằng Body-Normalized Spherical Retargeting (BNSR) — tính shoulder angles trong body frame của torso (robust với camera angle), và tính elbow_pitch là pronation đúng thay vì bend angle sai.

**Architecture:** `JointMapper` là class duy nhất cho mapping. Thêm `_build_body_frame()` lấy torso R từ hip+shoulder landmarks. `_arm_angles()` express `upper_arm` trong body frame trước khi decompose spherically. `elbow_pitch` tính bằng signed rotation của forearm quanh upper_arm axis (pronation). `IKJointMapper` bị xóa hoàn toàn.

**Tech Stack:** numpy, mediapipe, yaml, pytest

---

## File Map

| Action | File | Trách nhiệm |
|--------|------|------------|
| Modify | `gesture_joint/joint_mapper.py` | Thêm `_build_body_frame()`, fix `_arm_angles()` |
| Delete | `gesture_joint/ik_joint_mapper.py` | Không còn dùng |
| Modify | `gesture_joint/__init__.py` | Xóa import IKJointMapper |
| Modify | `tests/test_joint_mapper.py` | Xóa test bend angle, thêm test BNSR |
| Delete | `tests/test_ik_joint_mapper.py` | Không còn dùng |
| Modify | `demo_launcher.py` | Xóa IKJointMapper import nếu còn |
| Modify | `gesture_joint/configs/joint_limits.yaml` | Fix l_elbow_pitch safe_min = -2.0 (pronation cần âm) |

---

## Task 1: Fix joint_limits.yaml — elbow_pitch range

`l_elbow_pitch` và `r_elbow_pitch` hiện có `safe_min: 0.000`. Nhưng pronation cần range âm (sấp tay = âm, ngửa tay = dương).

**Files:**
- Modify: `gesture_joint/configs/joint_limits.yaml`

- [ ] **Step 1: Sửa safe_min cho elbow_pitch**

Trong `gesture_joint/configs/joint_limits.yaml`, thay:
```yaml
  l_elbow_pitch:
    sdk_idx: 4
    urdf_min: -2.270
    urdf_max: +2.270
    safe_min: 0.000
    safe_max: +2.000
    home: 0.0

  r_elbow_pitch:
    sdk_idx: 8
    urdf_min: -2.270
    urdf_max: +2.270
    safe_min: 0.000
    safe_max: +2.000
    home: 0.0
```
Thành:
```yaml
  l_elbow_pitch:
    sdk_idx: 4
    urdf_min: -2.270
    urdf_max: +2.270
    safe_min: -2.000
    safe_max: +2.000
    home: 0.0

  r_elbow_pitch:
    sdk_idx: 8
    urdf_min: -2.270
    urdf_max: +2.270
    safe_min: -2.000
    safe_max: +2.000
    home: 0.0
```

- [ ] **Step 2: Commit**
```bash
git add gesture_joint/configs/joint_limits.yaml
git commit -m "fix: elbow_pitch safe_min → -2.0 (pronation needs negative range)"
```

---

## Task 2: Rewrite joint_mapper.py với BNSR

**Files:**
- Modify: `gesture_joint/joint_mapper.py`

- [ ] **Step 1: Viết lại toàn bộ `gesture_joint/joint_mapper.py`**

```python
"""MediaPipe world landmarks → K1 Geek joint angles.

Algorithm: Body-Normalized Spherical Retargeting (BNSR)
  1. Build torso body frame from hip + shoulder landmarks
  2. Express upper_arm direction in body frame
  3. Spherical decomposition → shoulder_pitch, shoulder_roll
  4. Compute pronation (signed rotation of forearm around upper_arm axis) → elbow_pitch
  5. Clip to safe limits

MediaPipe world frame (verified from real K1 camera data):
  X+: person's LEFT  (left_shoulder.x > 0)
  Y+: DOWN           (shoulder.y ≈ -0.39, head ≈ -0.50)
  Z+: toward camera

K1 shoulder joint conventions (from URDF + MuJoCo FK):
  shoulder_roll  = 0     → arm horizontal (T-pose)
  shoulder_roll  = -1.57 → arm pointing DOWN (left arm HOME)
  shoulder_roll  = +1.57 → arm pointing DOWN (right arm HOME)
  shoulder_pitch = 0     → no forward/backward
  shoulder_pitch > 0     → arm toward camera (forward swing)

K1 elbow_pitch: axis Y = arm long axis → pronation/supination ONLY.
  elbow_pitch = 0    → palm neutral
  elbow_pitch > 0    → palm up (supination)
  elbow_pitch < 0    → palm down (pronation)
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
    l_elbow_yaw:      float = 0.0
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570   # HOME: arms down (mirror)
    r_elbow_pitch:    float = 0.0
    r_elbow_yaw:      float = 0.0
    valid:            bool  = False


class JointMapper:
    """Map MediaPipe landmarks → K1 JointAngles (8 DOF) via BNSR."""

    def __init__(self, limits: dict, params: dict):
        self._lim = limits['joints']
        ey_cfg = params.get('elbow_yaw', {})
        self._elbow_yaw_base_gain = ey_cfg.get('base_gain', ey_cfg.get('gain', 0.3))
        self._elbow_yaw_min_gain  = ey_cfg.get('min_gain', 0.05)
        self._last_l_elbow_pitch = 0.0
        self._last_r_elbow_pitch = 0.0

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
        lm  = pose.landmarks
        vis = pose.visibility

        R_body = self._build_body_frame(lm)

        l_wr = lm.get(int(LM.LEFT_WRIST),  None)
        r_wr = lm.get(int(LM.RIGHT_WRIST), None)
        try:
            l_sp, l_sr, l_ep, l_ey = self._arm_angles(
                lm[int(LM.LEFT_SHOULDER)], lm[int(LM.LEFT_ELBOW)],
                l_wr, side='left', R_body=R_body,
                elbow_vis=vis.get(int(LM.LEFT_ELBOW),  1.0),
                wrist_vis=vis.get(int(LM.LEFT_WRIST),  1.0))
            r_sp, r_sr, r_ep, r_ey = self._arm_angles(
                lm[int(LM.RIGHT_SHOULDER)], lm[int(LM.RIGHT_ELBOW)],
                r_wr, side='right', R_body=R_body,
                elbow_vis=vis.get(int(LM.RIGHT_ELBOW), 1.0),
                wrist_vis=vis.get(int(LM.RIGHT_WRIST), 1.0))
        except KeyError:
            return JointAngles(valid=False)

        if l_wr is not None:
            self._last_l_elbow_pitch = l_ep
        if r_wr is not None:
            self._last_r_elbow_pitch = r_ep

        return JointAngles(
            l_shoulder_pitch=l_sp, l_shoulder_roll=l_sr,
            l_elbow_pitch=l_ep,    l_elbow_yaw=l_ey,
            r_shoulder_pitch=r_sp, r_shoulder_roll=r_sr,
            r_elbow_pitch=r_ep,    r_elbow_yaw=r_ey, valid=True,
        )

    # ------------------------------------------------------------------
    # Body frame
    # ------------------------------------------------------------------

    def _build_body_frame(self, lm: dict) -> np.ndarray:
        """Build 3×3 rotation matrix R_body from torso landmarks.

        Returns identity if hip landmarks unavailable (graceful degradation).

        Body frame axes (columns of R_body):
          col 0 = X_body: points person's RIGHT  (right→left in MP = -X_mp)
          col 1 = Y_body: points person's UP     (opposite MP Y which is DOWN)
          col 2 = Z_body: points FORWARD (toward camera, same as MP Z+)

        Usage: v_body = R_body.T @ v_world
        """
        l_shd = lm.get(int(LM.LEFT_SHOULDER))
        r_shd = lm.get(int(LM.RIGHT_SHOULDER))
        l_hip = lm.get(int(LM.LEFT_HIP))
        r_hip = lm.get(int(LM.RIGHT_HIP))

        if l_shd is None or r_shd is None or l_hip is None or r_hip is None:
            return np.eye(3)

        shd_mid = (l_shd + r_shd) * 0.5
        hip_mid = (l_hip + r_hip) * 0.5

        # Y_body: torso up direction (hip→shoulder, then negate MP Y=down)
        up_raw = shd_mid - hip_mid
        norm_up = np.linalg.norm(up_raw)
        if norm_up < 1e-6:
            return np.eye(3)
        y_body = up_raw / norm_up   # already points UP in world (shoulder above hip)

        # X_body: person's right (right_shoulder - left_shoulder in MP = negative X_mp)
        right_raw = r_shd - l_shd   # MP: right_shd.x < 0, left_shd.x > 0 → points -X_mp
        # project out y_body component
        right_raw = right_raw - np.dot(right_raw, y_body) * y_body
        norm_right = np.linalg.norm(right_raw)
        if norm_right < 1e-6:
            return np.eye(3)
        x_body = right_raw / norm_right

        # Z_body: forward = cross(x_body, y_body)
        z_body = np.cross(x_body, y_body)
        z_norm = np.linalg.norm(z_body)
        if z_norm < 1e-6:
            return np.eye(3)
        z_body = z_body / z_norm

        # R_body columns = [x_body, y_body, z_body]
        return np.column_stack([x_body, y_body, z_body])

    # ------------------------------------------------------------------
    # Arm angles
    # ------------------------------------------------------------------

    def _arm_angles(self,
                    shoulder: np.ndarray,
                    elbow: np.ndarray,
                    wrist: np.ndarray | None,
                    side: str,
                    R_body: np.ndarray,
                    elbow_vis: float = 1.0,
                    wrist_vis: float = 1.0) -> tuple[float, float, float, float]:
        """Returns (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw).

        shoulder_pitch + shoulder_roll: from upper_arm direction in body frame.
        elbow_pitch: pronation angle of forearm around upper_arm axis.
        elbow_yaw: wrist twist (kept from previous approach).
        """
        upper_arm = elbow - shoulder
        n_ua = np.linalg.norm(upper_arm)
        home_roll = self._lim[f'{side[0]}_shoulder_roll']['home']
        last_ep   = self._last_l_elbow_pitch if side == 'left' else self._last_r_elbow_pitch

        if n_ua < 1e-6:
            return 0.0, home_roll, last_ep, 0.0

        ua_world = upper_arm / n_ua

        # Express upper_arm in body frame
        # R_body columns = [x_body, y_body, z_body], so v_body = R_body.T @ v_world
        ua_body = R_body.T @ ua_world

        # --- Shoulder Roll ---
        # elevation of arm in body frame
        # body frame: Y_body = UP, X_body = person-RIGHT
        # left arm HOME = pointing down = -Y_body direction → roll = -π/2
        # right arm HOME = pointing down = -Y_body direction → roll = +π/2
        if side == 'left':
            shoulder_roll = math.atan2(-ua_body[0], -ua_body[1]) - math.pi / 2
        else:
            shoulder_roll = math.pi / 2 - math.atan2(ua_body[0], -ua_body[1])

        # --- Shoulder Pitch ---
        # forward/backward swing: Z_body component
        # project upper_arm onto XY plane of body frame (lateral + vertical)
        xy_mag = math.sqrt(ua_body[0]**2 + ua_body[1]**2)
        shoulder_pitch = math.atan2(ua_body[2], max(xy_mag, 1e-4))

        shoulder_pitch = self._clip(shoulder_pitch, f'{side[0]}_shoulder_pitch')
        shoulder_roll  = self._clip(shoulder_roll,  f'{side[0]}_shoulder_roll')

        if wrist is None:
            return shoulder_pitch, shoulder_roll, last_ep, 0.0

        forearm = wrist - elbow
        n_fa = np.linalg.norm(forearm)
        if n_fa < 1e-6:
            return shoulder_pitch, shoulder_roll, last_ep, 0.0

        fa_world = forearm / n_fa

        # --- Elbow Pitch (pronation) ---
        # Signed rotation of forearm around upper_arm axis.
        # Reference: gravity direction projected onto plane ⊥ upper_arm
        # gravity in body frame = -Y_body = (0, -1, 0)_body → world = R_body @ [0,-1,0]
        gravity_body = np.array([0.0, -1.0, 0.0])
        gravity_world = R_body @ gravity_body

        # Project gravity onto plane ⊥ upper_arm (world)
        g_perp = gravity_world - np.dot(gravity_world, ua_world) * ua_world
        n_gp = np.linalg.norm(g_perp)

        # Project forearm onto plane ⊥ upper_arm
        fa_perp = fa_world - np.dot(fa_world, ua_world) * ua_world
        n_fp = np.linalg.norm(fa_perp)

        if n_gp > 0.05 and n_fp > 0.05:
            g_perp_n = g_perp / n_gp
            fa_perp_n = fa_perp / n_fp
            cos_ep = float(np.clip(np.dot(g_perp_n, fa_perp_n), -1.0, 1.0))
            cross = np.cross(g_perp_n, fa_perp_n)
            sign = float(np.sign(np.dot(cross, ua_world)))
            elbow_pitch = math.acos(cos_ep) * (sign if sign != 0 else 1.0)
        else:
            elbow_pitch = last_ep

        # --- Elbow Yaw (wrist twist) ---
        fa_perp_ua = fa_world - np.dot(fa_world, ua_world) * ua_world
        n_perp = np.linalg.norm(fa_perp_ua)
        elbow_yaw = 0.0

        if n_perp > 0.05:
            fa_perp_n = fa_perp_ua / n_perp
            z_ref = np.array([0.0, 0.0, 1.0])
            z_proj = z_ref - np.dot(z_ref, ua_world) * ua_world
            n_zp = np.linalg.norm(z_proj)
            if n_zp > 0.05:
                z_proj_n = z_proj / n_zp
                cos_ey = float(np.clip(np.dot(z_proj_n, fa_perp_n), -1.0, 1.0))
                cross_ey = np.cross(z_proj_n, fa_perp_n)
                sign_ey = float(np.sign(np.dot(cross_ey, ua_world)))
                elbow_yaw = math.acos(cos_ey) * (sign_ey if sign_ey != 0 else 1.0)

        elbow_pitch = self._clip(elbow_pitch, f'{side[0]}_elbow_pitch')
        elbow_vis = max(0.0, min(elbow_vis, 1.0))
        wrist_vis = max(0.0, min(wrist_vis, 1.0))
        adaptive_gain = max(self._elbow_yaw_min_gain,
                            self._elbow_yaw_base_gain * elbow_vis * wrist_vis)
        elbow_yaw = self._clip(elbow_yaw * adaptive_gain, f'{side[0]}_elbow_yaw')

        return shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw

    def _clip(self, val: float, joint_key: str) -> float:
        j = self._lim.get(joint_key, {})
        if 'fixed' in j:
            return float(j['fixed'])
        lo = j.get('safe_min', -math.pi)
        hi = j.get('safe_max',  math.pi)
        return float(np.clip(val, lo, hi))
```

- [ ] **Step 2: Commit**
```bash
git add gesture_joint/joint_mapper.py
git commit -m "refactor: BNSR joint mapper — body frame + pronation elbow_pitch"
```

---

## Task 3: Xóa IKJointMapper

**Files:**
- Delete: `gesture_joint/ik_joint_mapper.py`
- Delete: `tests/test_ik_joint_mapper.py`
- Modify: `gesture_joint/__init__.py`

- [ ] **Step 1: Xóa files**
```bash
rm gesture_joint/ik_joint_mapper.py
rm tests/test_ik_joint_mapper.py
```

- [ ] **Step 2: Sửa `gesture_joint/__init__.py`**

Xóa dòng `from .ik_joint_mapper import IKJointMapper`, giữ lại:
```python
"""Gesture Imitation Joint-Based — Booster K1 Geek.

Pipeline: AsyncPoseEstimator → JointMapper → MultiJointFilter → JointController

Modules:
    pose_estimator  - MediaPipe LIVE_STREAM (AsyncPoseEstimator + PoseResult)
    joint_mapper    - BNSR geometric → JointAngles (8 DOF)
    one_euro_filter - Adaptive per-joint smoother (MultiJointFilter)
    arm_controller  - SDK ArmController + RotateHead wrapper (JointController)
"""
from .joint_mapper import JointAngles, JointMapper
from .one_euro_filter import MultiJointFilter
from .pose_estimator import PoseEstimator, PoseResult, AsyncPoseEstimator
from .arm_controller import JointController
from .feedback_controller import FeedbackController, FeedbackControllerDryRun
```

- [ ] **Step 3: Commit**
```bash
git add gesture_joint/__init__.py
git commit -m "chore: remove IKJointMapper — superseded by BNSR"
```

---

## Task 4: Viết lại tests/test_joint_mapper.py

Tests cũ test bend angle (sai concept). Viết lại để test BNSR đúng.

**Files:**
- Modify: `tests/test_joint_mapper.py`

- [ ] **Step 1: Viết lại test file**

```python
"""Tests for BNSR JointMapper.

Test conventions:
  MediaPipe world frame: X+ = person LEFT, Y+ = DOWN, Z+ = toward camera
  Person standing upright, facing camera.
  Hip landmarks added for body frame construction.
"""
import sys, math
import numpy as np
import pytest
sys.path.insert(0, '..')
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM


def _pose(overrides: dict = {}) -> PoseResult:
    """Default pose: người đứng thẳng, tay thả xuống."""
    defaults = {
        # Hips (for body frame)
        int(LM.LEFT_HIP):       np.array([ 0.100, -0.050,  0.000]),
        int(LM.RIGHT_HIP):      np.array([-0.100, -0.050,  0.000]),
        # Shoulders
        int(LM.LEFT_SHOULDER):  np.array([ 0.170, -0.390,  0.000]),
        int(LM.RIGHT_SHOULDER): np.array([-0.170, -0.390,  0.000]),
        # Elbows (directly below shoulder → arm pointing DOWN in MP)
        int(LM.LEFT_ELBOW):     np.array([ 0.170, -0.150,  0.000]),
        int(LM.RIGHT_ELBOW):    np.array([-0.170, -0.150,  0.000]),
        # Wrists (continuing down)
        int(LM.LEFT_WRIST):     np.array([ 0.170,  0.080,  0.000]),
        int(LM.RIGHT_WRIST):    np.array([-0.170,  0.080,  0.000]),
    }
    defaults.update(overrides)
    return PoseResult(valid=True, landmarks=defaults,
                      visibility={k: 1.0 for k in defaults})


def _mapper() -> JointMapper:
    return JointMapper.from_config(
        'gesture_joint/configs/joint_limits.yaml',
        'gesture_joint/configs/mapper_params.yaml')


# ------------------------------------------------------------------
# Invalid pose
# ------------------------------------------------------------------

def test_invalid_pose_returns_invalid():
    angles = _mapper().compute(PoseResult(valid=False, landmarks={}))
    assert not angles.valid


# ------------------------------------------------------------------
# Shoulder roll — arm elevation
# ------------------------------------------------------------------

def test_arms_down_gives_home_roll():
    """Tay thả xuống → shoulder_roll ≈ HOME (-1.57 left, +1.57 right)."""
    angles = _mapper().compute(_pose())
    assert angles.valid
    assert abs(angles.l_shoulder_roll - (-1.570)) < 0.35, \
        f"l_roll expected ~-1.57, got {angles.l_shoulder_roll:.3f}"
    assert abs(angles.r_shoulder_roll - (+1.570)) < 0.35, \
        f"r_roll expected ~+1.57, got {angles.r_shoulder_roll:.3f}"


def test_arm_raised_sideways_gives_small_roll():
    """Tay dang ngang (T-pose) → shoulder_roll ≈ 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW):  np.array([0.400, -0.390, 0.0]),
        int(LM.LEFT_WRIST):  np.array([0.600, -0.390, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert abs(angles.l_shoulder_roll) < 0.4, \
        f"T-pose should give roll≈0, got {angles.l_shoulder_roll:.3f}"


def test_arm_raised_up_gives_positive_roll():
    """Tay giơ thẳng lên → shoulder_roll > 1.0."""
    pose = _pose({
        int(LM.LEFT_ELBOW):  np.array([ 0.170, -0.630, 0.0]),
        int(LM.LEFT_WRIST):  np.array([ 0.170, -0.860, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.l_shoulder_roll > 1.0, \
        f"Arm up should give large roll, got {angles.l_shoulder_roll:.3f}"


# ------------------------------------------------------------------
# Shoulder pitch — forward/backward
# ------------------------------------------------------------------

def test_arm_forward_gives_positive_pitch():
    """Tay đưa ra trước camera (Z+) → shoulder_pitch > 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW):  np.array([0.170, -0.390, 0.24]),
        int(LM.LEFT_WRIST):  np.array([0.170, -0.390, 0.48]),
    })
    angles = _mapper().compute(pose)
    assert angles.l_shoulder_pitch > 0.2, \
        f"Arm forward should give positive pitch, got {angles.l_shoulder_pitch:.3f}"


def test_arm_backward_gives_negative_pitch():
    """Tay đưa ra sau (Z-) → shoulder_pitch < 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW):  np.array([0.170, -0.390, -0.24]),
        int(LM.LEFT_WRIST):  np.array([0.170, -0.390, -0.48]),
    })
    angles = _mapper().compute(pose)
    assert angles.l_shoulder_pitch < -0.2, \
        f"Arm backward should give negative pitch, got {angles.l_shoulder_pitch:.3f}"


def test_arm_down_gives_zero_pitch():
    """Tay thả xuống (HOME) → shoulder_pitch ≈ 0."""
    angles = _mapper().compute(_pose())
    assert abs(angles.l_shoulder_pitch) < 0.3, \
        f"Arm down should give pitch≈0, got {angles.l_shoulder_pitch:.3f}"


# ------------------------------------------------------------------
# Elbow pitch — pronation (NOT bend angle)
# ------------------------------------------------------------------

def test_palm_neutral_gives_zero_elbow_pitch():
    """Tay thả xuống, cổ tay thẳng theo trọng lực → elbow_pitch ≈ 0."""
    # forearm points straight down = same direction as gravity reference
    angles = _mapper().compute(_pose())
    assert abs(angles.l_elbow_pitch) < 0.5, \
        f"Neutral forearm should give elbow_pitch≈0, got {angles.l_elbow_pitch:.3f}"


def test_palm_up_gives_positive_elbow_pitch():
    """Cẳng tay xoay ngửa (supination) → elbow_pitch > 0.
    
    Setup: tay ngang (T-pose), wrist xoay lên trên so với elbow.
    upper_arm points right (+X_mp), forearm points up (-Y_mp) 
    → forearm has rotated away from gravity direction.
    """
    pose = _pose({
        # Left arm horizontal (T-pose)
        int(LM.LEFT_ELBOW):  np.array([0.400, -0.390, 0.0]),
        # Wrist above elbow = palm facing up = supination
        int(LM.LEFT_WRIST):  np.array([0.400, -0.630, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.l_elbow_pitch > 0.3, \
        f"Palm-up (supination) should give positive elbow_pitch, got {angles.l_elbow_pitch:.3f}"


def test_palm_down_gives_negative_elbow_pitch():
    """Cẳng tay xoay sấp (pronation) → elbow_pitch < 0.
    
    Setup: tay ngang (T-pose), wrist xoay xuống dưới so với elbow.
    """
    pose = _pose({
        int(LM.LEFT_ELBOW):  np.array([0.400, -0.390, 0.0]),
        # Wrist below elbow = palm facing down = pronation
        int(LM.LEFT_WRIST):  np.array([0.400, -0.150, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.l_elbow_pitch < -0.3, \
        f"Palm-down (pronation) should give negative elbow_pitch, got {angles.l_elbow_pitch:.3f}"


# ------------------------------------------------------------------
# Body frame robustness
# ------------------------------------------------------------------

def test_tilted_person_gives_same_roll_as_upright():
    """Người nghiêng sang trái 15° → shoulder_roll không đổi nhiều.
    
    Body frame normalization phải loại bỏ camera/tilt artifacts.
    """
    tilt = 0.26  # ~15 degrees in radians
    cos_t, sin_t = math.cos(tilt), math.sin(tilt)

    def tilt_point(p):
        # Rotate around Z axis (tilt left)
        return np.array([
            cos_t * p[0] - sin_t * p[1],
            sin_t * p[0] + cos_t * p[1],
            p[2]
        ])

    base = _pose()
    tilted_lm = {k: tilt_point(v) for k, v in base.landmarks.items()}
    tilted_pose = PoseResult(valid=True, landmarks=tilted_lm,
                             visibility={k: 1.0 for k in tilted_lm})

    mapper = _mapper()
    angles_upright = mapper.compute(_pose())
    angles_tilted  = mapper.compute(tilted_pose)

    # Body frame should compensate — roll should be similar
    diff = abs(angles_upright.l_shoulder_roll - angles_tilted.l_shoulder_roll)
    assert diff < 0.3, \
        f"Tilt should not change roll much: upright={angles_upright.l_shoulder_roll:.3f}, " \
        f"tilted={angles_tilted.l_shoulder_roll:.3f}, diff={diff:.3f}"


# ------------------------------------------------------------------
# Missing landmarks
# ------------------------------------------------------------------

def test_missing_wrist_holds_last_elbow_pitch():
    """Wrist không visible → giữ last known elbow_pitch."""
    mapper = _mapper()
    # First frame: compute with wrist
    pose1 = _pose({
        int(LM.LEFT_ELBOW):  np.array([0.400, -0.390, 0.0]),
        int(LM.LEFT_WRIST):  np.array([0.400, -0.630, 0.0]),
    })
    a1 = mapper.compute(pose1)
    last_ep = a1.l_elbow_pitch

    # Second frame: no wrist
    lm2 = {k: v for k, v in pose1.landmarks.items()
           if k != int(LM.LEFT_WRIST)}
    pose2 = PoseResult(valid=True, landmarks=lm2,
                       visibility={k: 1.0 for k in lm2})
    a2 = mapper.compute(pose2)
    assert a2.l_elbow_pitch == last_ep, \
        f"Expected last_ep={last_ep:.3f}, got {a2.l_elbow_pitch:.3f}"


def test_missing_hips_falls_back_to_identity_frame():
    """Không có hip landmarks → dùng identity body frame (không crash)."""
    lm = {k: v for k, v in _pose().landmarks.items()
          if k not in [int(LM.LEFT_HIP), int(LM.RIGHT_HIP)]}
    pose = PoseResult(valid=True, landmarks=lm, visibility={k: 1.0 for k in lm})
    angles = _mapper().compute(pose)
    assert angles.valid  # không crash, trả kết quả hợp lệ


# ------------------------------------------------------------------
# Safe limits respected
# ------------------------------------------------------------------

def test_output_within_safe_limits():
    """Tất cả joints phải nằm trong safe limits."""
    mapper = _mapper()
    lim = mapper._lim
    angles = mapper.compute(_pose())
    assert angles.valid

    checks = [
        ('l_shoulder_pitch', angles.l_shoulder_pitch),
        ('l_shoulder_roll',  angles.l_shoulder_roll),
        ('l_elbow_pitch',    angles.l_elbow_pitch),
        ('l_elbow_yaw',      angles.l_elbow_yaw),
        ('r_shoulder_pitch', angles.r_shoulder_pitch),
        ('r_shoulder_roll',  angles.r_shoulder_roll),
        ('r_elbow_pitch',    angles.r_elbow_pitch),
        ('r_elbow_yaw',      angles.r_elbow_yaw),
    ]
    for name, val in checks:
        lo = lim[name]['safe_min']
        hi = lim[name]['safe_max']
        assert lo <= val <= hi, \
            f"{name}={val:.3f} outside [{lo}, {hi}]"
```

- [ ] **Step 2: Chạy tests để xác nhận pass**
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
pytest tests/test_joint_mapper.py -v
```
Expected: tất cả PASS.

- [ ] **Step 3: Commit**
```bash
git add tests/test_joint_mapper.py
git commit -m "test: rewrite joint_mapper tests for BNSR (body frame + pronation)"
```

---

## Task 5: Kiểm tra demo_launcher.py và sim/joint_sim.py

- [ ] **Step 1: Kiểm tra không còn import IKJointMapper**
```bash
grep -n "IKJointMapper\|ik_joint_mapper" demo_launcher.py sim/joint_sim.py
```
Expected: không có output. Nếu có → xóa dòng đó.

- [ ] **Step 2: Chạy full test suite**
```bash
pytest tests/ -v --ignore=tests/test_ik_joint_mapper.py 2>/dev/null || pytest tests/ -v
```
Expected: tất cả relevant tests PASS.

- [ ] **Step 3: Commit cuối**
```bash
git add -A
git commit -m "chore: cleanup IK references from demo_launcher and sim"
```
