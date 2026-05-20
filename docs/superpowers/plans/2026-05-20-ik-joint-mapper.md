# IK-Based Joint Mapper Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Thay thế geometric decomposition (atan2) trong `JointMapper` bằng IK solver dùng `ikpy` + URDF K1, nhận wrist position từ MediaPipe làm input thay vì góc cánh tay.

**Architecture:** MediaPipe cung cấp wrist world position (3D) → scale theo tỉ lệ người/robot → `ikpy` chain solver tính ngược ra [shoulder_pitch, shoulder_roll, elbow_pitch] → elbow_yaw tính riêng từ forearm vector → gửi xuống ArmController. `JointMapper` cũ được thay bằng `IKJointMapper` với cùng interface (`compute(pose) → JointAngles`).

**Tech Stack:** `ikpy==3.4`, `numpy`, URDF `/home/tdkhanh/Desktop/Booster/booster_assets/robots/K1/K1_22dof.urdf`, MediaPipe world landmarks.

---

## File Structure

| File | Action | Responsibility |
|---|---|---|
| `gesture_joint/ik_joint_mapper.py` | **Create** | IKJointMapper class — wrist IK solver |
| `gesture_joint/joint_mapper.py` | **Modify** | Giữ nguyên JointAngles dataclass, xoá JointMapper class |
| `tests/test_ik_joint_mapper.py` | **Create** | Tests cho IKJointMapper |
| `requirements.txt` | **Modify** | Thêm `ikpy==3.4` |
| `demo_launcher.py` | **Modify** | Import IKJointMapper thay JointMapper |
| `demo_joint.py` | **Modify** | Import IKJointMapper thay JointMapper |
| `sim/joint_sim.py` | **Modify** | Import IKJointMapper thay JointMapper |

---

## Task 1: Cài ikpy và xác nhận URDF load được

**Files:**
- Modify: `requirements.txt`

- [ ] **Step 1: Cài ikpy**

```bash
pip install ikpy==3.4
```

Expected output: `Successfully installed ikpy-3.4`

- [ ] **Step 2: Xác nhận ikpy load URDF K1**

```bash
python -c "
import ikpy.chain
chain = ikpy.chain.Chain.from_urdf_file(
    '/home/tdkhanh/Desktop/Booster/booster_assets/robots/K1/K1_22dof.urdf',
    base_elements=['Trunk'],
    active_links_mask=[False, True, True, True, False]  # pitch, roll, elbow_pitch active
)
print('Links:', [l.name for l in chain.links])
print('OK — chain length:', len(chain.links))
"
```

Expected: in ra tên các links bao gồm `ALeft_Shoulder_Pitch`, `Left_Shoulder_Roll`, `Left_Elbow_Pitch`.

- [ ] **Step 3: Thêm ikpy vào requirements.txt**

Sửa `requirements.txt`:
```
mediapipe==0.10.35
mujoco==3.7.0
opencv-python==4.13.0.86
numpy>=1.24
pyyaml>=6.0
ikpy==3.4
```

- [ ] **Step 4: Commit**

```bash
git add requirements.txt
git commit -m "chore: add ikpy dependency for IK-based joint mapping"
```

---

## Task 2: Viết IKJointMapper với failing tests

**Files:**
- Create: `gesture_joint/ik_joint_mapper.py`
- Create: `tests/test_ik_joint_mapper.py`

- [ ] **Step 1: Viết failing tests trước**

Tạo `tests/test_ik_joint_mapper.py`:

```python
"""Tests for IKJointMapper — IK-based wrist position → joint angles."""
import sys, math
import numpy as np
import pytest

sys.path.insert(0, '..')
from gesture_joint.ik_joint_mapper import IKJointMapper
from gesture_joint.joint_mapper import JointAngles
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM


URDF = '/home/tdkhanh/Desktop/Booster/booster_assets/robots/K1/K1_22dof.urdf'
CFG  = 'gesture_joint/configs/joint_limits.yaml'


def _pose(lm_dict: dict) -> PoseResult:
    """Tạo PoseResult từ dict {landmark_id: np.array([x,y,z])}."""
    return PoseResult(valid=True, landmarks=lm_dict)


def _mapper():
    return IKJointMapper.from_config(CFG, urdf_path=URDF)


# --- Tư thế cơ bản ---

def test_invalid_pose_returns_invalid():
    angles = _mapper().compute(PoseResult(valid=False, landmarks={}))
    assert not angles.valid


def test_arms_hanging_home_position():
    """Tay thả xuống tự nhiên → shoulder_roll gần HOME (±1.57)."""
    # MP world: Y+ = down, vai ở gốc, cổ tay ở dưới vai
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0,  0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0,  0.2, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0,  0.4, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0,  0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0,  0.2, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0,  0.4, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    # Tay thả xuống → l_shoulder_roll âm (arms down convention K1)
    assert angles.l_shoulder_roll < -0.8, f"Expected arms-down roll, got {angles.l_shoulder_roll:.3f}"
    assert angles.r_shoulder_roll >  0.8, f"Expected arms-down roll, got {angles.r_shoulder_roll:.3f}"


def test_arms_tpose_roll_near_zero():
    """Tay T-pose (ngang) → shoulder_roll gần 0."""
    # MP: X+ = left, tay trái duỗi sang trái
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.4, 0.0, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.4, 0.0, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    assert abs(angles.l_shoulder_roll) < 0.3, f"T-pose roll should ~0, got {angles.l_shoulder_roll:.3f}"
    assert abs(angles.r_shoulder_roll) < 0.3, f"T-pose roll should ~0, got {angles.r_shoulder_roll:.3f}"


def test_arm_raised_overhead():
    """Giơ tay thẳng lên đầu → shoulder_roll lớn (gần ±1.57)."""
    # MP: Y- = up, wrist thẳng lên trên vai
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0,  0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0, -0.2, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0, -0.4, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0,  0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0, -0.2, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0, -0.4, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    # Giơ thẳng lên: roll phải lớn
    assert angles.l_shoulder_roll > 1.2, f"Overhead: l_roll should >1.2, got {angles.l_shoulder_roll:.3f}"
    assert angles.r_shoulder_roll < -1.2, f"Overhead: r_roll should <-1.2, got {angles.r_shoulder_roll:.3f}"


def test_elbow_bent():
    """Gập khuỷu 90° → elbow_pitch > 0."""
    # Tay trái: shoulder tại gốc, elbow ngang, wrist gập xuống
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.2, 0.2, 0.0]),  # gập xuống 90°
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.2, 0.2, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    assert angles.l_elbow_pitch > 0.3, f"Bent elbow should >0.3, got {angles.l_elbow_pitch:.3f}"


def test_output_within_safe_limits():
    """Mọi output phải nằm trong safe limits."""
    import yaml
    with open(CFG) as f:
        cfg = yaml.safe_load(f)
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, -0.3, 0.1]),
        int(LM.LEFT_ELBOW):    np.array([0.1, -0.15, 0.05]),
        int(LM.LEFT_WRIST):    np.array([0.2, -0.05, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, -0.3, 0.1]),
        int(LM.RIGHT_ELBOW):   np.array([-0.1, -0.15, 0.05]),
        int(LM.RIGHT_WRIST):   np.array([-0.2, -0.05, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    for name, val in [
        ('l_shoulder_pitch', angles.l_shoulder_pitch),
        ('l_shoulder_roll',  angles.l_shoulder_roll),
        ('l_elbow_pitch',    angles.l_elbow_pitch),
    ]:
        j = cfg['joints'][name]
        assert j['safe_min'] <= val <= j['safe_max'], \
            f"{name}={val:.3f} out of [{j['safe_min']}, {j['safe_max']}]"


def test_symmetry_mirrored_pose():
    """Tư thế đối xứng → l và r đối xứng gương."""
    lm = {
        int(LM.LEFT_SHOULDER): np.array([ 0.1, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([ 0.2, -0.1, 0.0]),
        int(LM.LEFT_WRIST):    np.array([ 0.3, -0.2, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([-0.1, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, -0.1, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.3, -0.2, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    assert abs(angles.l_shoulder_pitch - angles.r_shoulder_pitch) < 0.1
    assert abs(angles.l_shoulder_roll  + angles.r_shoulder_roll)  < 0.2
    assert abs(angles.l_elbow_pitch    - angles.r_elbow_pitch)    < 0.1
```

- [ ] **Step 2: Chạy tests — phải FAIL**

```bash
python -m pytest tests/test_ik_joint_mapper.py -v 2>&1 | head -20
```

Expected: `ModuleNotFoundError: No module named 'gesture_joint.ik_joint_mapper'`

- [ ] **Step 3: Commit failing tests**

```bash
git add tests/test_ik_joint_mapper.py
git commit -m "test: add failing tests for IKJointMapper"
```

---

## Task 3: Implement IKJointMapper

**Files:**
- Create: `gesture_joint/ik_joint_mapper.py`

- [ ] **Step 1: Tạo file `gesture_joint/ik_joint_mapper.py`**

```python
"""IK-based joint mapper: MediaPipe wrist position → K1 joint angles.

Replaces geometric atan2 decomposition with ikpy IK solver.
Pipeline:
  1. Extract wrist world position relative to shoulder (MediaPipe)
  2. Scale human arm length → robot arm length
  3. Solve IK for left/right arm chains (shoulder_pitch, shoulder_roll, elbow_pitch)
  4. Compute elbow_yaw from forearm vector (geometric, same as before)
  5. Clip to safe limits

K1 arm chain (URDF, left):
  Trunk → [Shoulder_Pitch Y] → Left_Arm_1
        → [Shoulder_Roll  X] → Left_Arm_2
        → [Elbow_Pitch    Y] → Left_Arm_3
        → [Elbow_Yaw      Z] → left_hand_link

MediaPipe world frame:
  X+: person LEFT, Y+: DOWN, Z+: toward camera
"""
from __future__ import annotations
import math
import os

import numpy as np
import yaml
import ikpy.chain
import ikpy.utils.plot as plot_utils
from mediapipe.tasks.python.vision import PoseLandmark as LM

from .joint_mapper import JointAngles
from .pose_estimator import PoseResult

# ikpy active_links_mask: True = joint is controlled by IK
# Chain has: [base_link, pitch_joint, roll_joint, elbow_pitch_joint, elbow_yaw_joint, hand_link]
# We solve only pitch+roll+elbow_pitch (3 DOF), fix elbow_yaw=0 during IK
_LEFT_ACTIVE  = [False, True, True, True, False, False]
_RIGHT_ACTIVE = [False, True, True, True, False, False]

# Joints to extract from ikpy solution (1-indexed into chain.links)
_PITCH_IDX = 1
_ROLL_IDX  = 2
_ELBOW_IDX = 3


class IKJointMapper:
    """Map MediaPipe landmarks → K1 JointAngles via IK solver."""

    def __init__(self, limits: dict, urdf_path: str,
                 human_arm_length: float = 0.55,
                 elbow_yaw_gain: float = 0.3):
        self._lim = limits['joints']
        self._elbow_yaw_gain = elbow_yaw_gain

        # Scale factor: human arm → robot arm (in URDF units = meters)
        # Robot upper_arm ≈ 0.068m, forearm ≈ 0.1215m, total ≈ 0.190m
        robot_arm_length = 0.068 + 0.1215  # from URDF joint origins
        self._scale = robot_arm_length / human_arm_length

        # Build ikpy chains from URDF
        self._chain_l = ikpy.chain.Chain.from_urdf_file(
            urdf_path,
            base_elements=["Trunk", "Left_Arm_1"],
            base_element_type="link",
            active_links_mask=_LEFT_ACTIVE,
        )
        self._chain_r = ikpy.chain.Chain.from_urdf_file(
            urdf_path,
            base_elements=["Trunk", "Right_Arm_1"],
            base_element_type="link",
            active_links_mask=_RIGHT_ACTIVE,
        )

    @classmethod
    def from_config(cls, limits_path: str, urdf_path: str,
                    human_arm_length: float = 0.55,
                    elbow_yaw_gain: float = 0.3) -> 'IKJointMapper':
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        return cls(limits, urdf_path,
                   human_arm_length=human_arm_length,
                   elbow_yaw_gain=elbow_yaw_gain)

    def compute(self, pose: PoseResult) -> JointAngles:
        if not pose.valid:
            return JointAngles(valid=False)
        lm = pose.landmarks
        try:
            l_sp, l_sr, l_ep, l_ey = self._solve_arm(
                lm[int(LM.LEFT_SHOULDER)],
                lm[int(LM.LEFT_ELBOW)],
                lm[int(LM.LEFT_WRIST)],
                self._chain_l, side='left')
            r_sp, r_sr, r_ep, r_ey = self._solve_arm(
                lm[int(LM.RIGHT_SHOULDER)],
                lm[int(LM.RIGHT_ELBOW)],
                lm[int(LM.RIGHT_WRIST)],
                self._chain_r, side='right')
        except (KeyError, Exception):
            return JointAngles(valid=False)

        return JointAngles(
            l_shoulder_pitch=l_sp, l_shoulder_roll=l_sr,
            l_elbow_pitch=l_ep,    l_elbow_yaw=l_ey,
            r_shoulder_pitch=r_sp, r_shoulder_roll=r_sr,
            r_elbow_pitch=r_ep,    r_elbow_yaw=r_ey,
            valid=True,
        )

    def _solve_arm(self, shoulder: np.ndarray, elbow: np.ndarray,
                   wrist: np.ndarray, chain: ikpy.chain.Chain,
                   side: str) -> tuple[float, float, float, float]:
        """Solve IK for one arm. Returns (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw)."""

        # Step 1: wrist position relative to shoulder in MediaPipe frame
        wrist_rel_mp = wrist - shoulder  # [dx, dy, dz]

        # Step 2: Convert MP frame → robot URDF frame
        # MP:    X+ = person LEFT,  Y+ = DOWN,  Z+ = toward camera
        # URDF:  X+ = forward,      Y+ = UP,    Z+ = person LEFT (right-hand)
        # Mapping: mp_X → urdf_Z, mp_Y → urdf_-Y (flip), mp_Z → urdf_X
        wrist_rel_robot = np.array([
             wrist_rel_mp[2],   # mp_Z → urdf_X (forward)
            -wrist_rel_mp[1],   # mp_Y → urdf_-Y (flip up/down)
             wrist_rel_mp[0],   # mp_X → urdf_Z (left)
        ])

        # Step 3: Scale human arm → robot arm
        wrist_target = wrist_rel_robot * self._scale

        # Step 4: IK solve
        # ikpy expects 4x4 transform matrix or just position
        target_matrix = np.eye(4)
        target_matrix[:3, 3] = wrist_target

        ik_angles = chain.inverse_kinematics_frame(
            target_matrix,
            initial_position=None,
            orientation_mode=None,  # position only, ignore orientation
        )

        # Step 5: Extract joint angles [base=0, pitch, roll, elbow, yaw, hand=0]
        shoulder_pitch = float(ik_angles[_PITCH_IDX])
        shoulder_roll  = float(ik_angles[_ROLL_IDX])
        elbow_pitch    = float(ik_angles[_ELBOW_IDX])

        # Step 6: Elbow yaw from forearm vector (geometric, same approach as before)
        elbow_yaw = self._compute_elbow_yaw(shoulder, elbow, wrist, side)

        # Step 7: Clip to safe limits
        shoulder_pitch = self._clip(shoulder_pitch, f'{side[0]}_shoulder_pitch')
        shoulder_roll  = self._clip(shoulder_roll,  f'{side[0]}_shoulder_roll')
        elbow_pitch    = self._clip(elbow_pitch,    f'{side[0]}_elbow_pitch')
        elbow_yaw      = self._clip(elbow_yaw * self._elbow_yaw_gain, f'{side[0]}_elbow_yaw')

        return shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw

    def _compute_elbow_yaw(self, shoulder: np.ndarray, elbow: np.ndarray,
                            wrist: np.ndarray, side: str) -> float:
        """Forearm rotation (pronation/supination) — geometric projection."""
        upper_arm = elbow - shoulder
        forearm   = wrist  - elbow
        n_ua = np.linalg.norm(upper_arm)
        n_fa = np.linalg.norm(forearm)
        if n_ua < 1e-6 or n_fa < 1e-6:
            return 0.0

        ua_n = upper_arm / n_ua
        fa_n = forearm   / n_fa

        fa_perp = fa_n - np.dot(fa_n, ua_n) * ua_n
        n_perp  = np.linalg.norm(fa_perp)
        if n_perp < 0.05:
            return 0.0

        fa_perp_n = fa_perp / n_perp
        z_ref  = np.array([0.0, 0.0, 1.0])
        z_proj = z_ref - np.dot(z_ref, ua_n) * ua_n
        n_zp   = np.linalg.norm(z_proj)
        if n_zp < 0.05:
            return 0.0

        z_proj_n = z_proj / n_zp
        cos_ey   = float(np.clip(np.dot(z_proj_n, fa_perp_n), -1.0, 1.0))
        cross    = np.cross(z_proj_n, fa_perp_n)
        sign     = float(np.sign(np.dot(cross, ua_n)))
        return math.acos(cos_ey) * (sign if sign != 0 else 1.0)

    def _clip(self, val: float, joint_key: str) -> float:
        j = self._lim.get(joint_key, {})
        if 'fixed' in j:
            return float(j['fixed'])
        lo = j.get('safe_min', -math.pi)
        hi = j.get('safe_max',  math.pi)
        return float(np.clip(val, lo, hi))
```

- [ ] **Step 2: Chạy tests — phải PASS**

```bash
python -m pytest tests/test_ik_joint_mapper.py -v
```

Expected: tất cả 7 tests PASS. Nếu có test fail, debug từng test.

- [ ] **Step 3: Chạy toàn bộ test suite**

```bash
python -m pytest tests/ -q
```

Expected: tất cả tests pass, không có regression.

- [ ] **Step 4: Commit**

```bash
git add gesture_joint/ik_joint_mapper.py tests/test_ik_joint_mapper.py
git commit -m "feat: add IKJointMapper — wrist IK via ikpy replaces atan2 decomposition"
```

---

## Task 4: Wire IKJointMapper vào pipeline

**Files:**
- Modify: `demo_launcher.py`
- Modify: `demo_joint.py`
- Modify: `sim/joint_sim.py`
- Modify: `gesture_joint/__init__.py`

- [ ] **Step 1: Cập nhật `gesture_joint/__init__.py`**

```python
# gesture_joint/__init__.py
from .joint_mapper import JointAngles
from .ik_joint_mapper import IKJointMapper
from .one_euro_filter import MultiJointFilter
from .pose_estimator import PoseEstimator, PoseResult, AsyncPoseEstimator
from .arm_controller import JointController
from .feedback_controller import FeedbackController, FeedbackControllerDryRun
```

- [ ] **Step 2: Sửa `sim/joint_sim.py`**

Tìm và thay:
```python
# Dòng cũ:
from gesture_joint.joint_mapper import JointMapper, JointAngles
# Dòng mới:
from gesture_joint.joint_mapper import JointAngles
from gesture_joint.ik_joint_mapper import IKJointMapper
```

Tìm và thay trong hàm `run()`:
```python
# Dòng cũ:
mapper = JointMapper.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    os.path.join(CFG_DIR, 'mapper_params.yaml'))

# Dòng mới:
URDF_PATH = os.path.abspath(os.path.join(
    os.path.dirname(__file__), '..', '..',
    'booster_assets', 'robots', 'K1', 'K1_22dof.urdf'))
mapper = IKJointMapper.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    urdf_path=URDF_PATH)
```

- [ ] **Step 3: Sửa `demo_joint.py`**

Tìm và thay:
```python
# Dòng cũ:
from gesture_joint.joint_mapper import JointMapper, JointAngles
# Dòng mới:
from gesture_joint.joint_mapper import JointAngles
from gesture_joint.ik_joint_mapper import IKJointMapper
```

Tìm và thay trong `main()`:
```python
# Dòng cũ:
mapper = JointMapper.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    os.path.join(CFG_DIR, 'mapper_params.yaml'))
# Dòng mới:
URDF_PATH = os.path.abspath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..',
    'booster_assets', 'robots', 'K1', 'K1_22dof.urdf'))
mapper = IKJointMapper.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    urdf_path=URDF_PATH)
```

- [ ] **Step 4: Sửa `demo_launcher.py`**

Tìm và thay (trong `run_demo()`):
```python
# Dòng cũ:
from gesture_joint.joint_mapper import JointMapper, JointAngles
# hoặc nếu import ở top-level:
# from gesture_joint.joint_mapper import JointMapper

# Dòng mới (thêm vào import trong run_demo):
from gesture_joint.ik_joint_mapper import IKJointMapper
```

Tìm và thay mapper initialization trong `run_demo()`:
```python
# Dòng cũ:
mapper = JointMapper.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    os.path.join(CFG_DIR, 'mapper_params.yaml'))
# Dòng mới:
URDF_PATH = os.path.abspath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..',
    'booster_assets', 'robots', 'K1', 'K1_22dof.urdf'))
mapper = IKJointMapper.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    urdf_path=URDF_PATH)
```

- [ ] **Step 5: Chạy smoke test — sim demo**

```bash
python sim/joint_sim.py --demo
```

Expected: MuJoCo viewer mở, robot vẫy tay (demo animation, không dùng IK).

- [ ] **Step 6: Chạy toàn bộ tests**

```bash
python -m pytest tests/ -q
```

Expected: tất cả pass.

- [ ] **Step 7: Commit**

```bash
git add gesture_joint/__init__.py sim/joint_sim.py demo_joint.py demo_launcher.py
git commit -m "feat: wire IKJointMapper into demo and sim pipelines"
```

---

## Task 5: Test thực tế với video

**Files:** không thay đổi code

- [ ] **Step 1: Chạy sim với video**

```bash
python sim/joint_sim.py --input /home/tdkhanh/Desktop/Booster/IMG_1941.MOV
```

Quan sát:
- Robot có follow gesture tốt hơn không?
- Khi giơ tay lên cao, robot có giơ lên được không?
- Có jitter (rung) bất thường không?

- [ ] **Step 2: Nếu có jitter — tune human_arm_length**

Scale sai gây ra IK solution không ổn định. Thử:
```python
# Trong IKJointMapper.from_config(), thêm param
mapper = IKJointMapper.from_config(
    cfg, urdf_path=URDF_PATH,
    human_arm_length=0.50  # thử 0.45, 0.50, 0.55, 0.60
)
```

- [ ] **Step 3: Nếu IK solution nhảy lung tung khi tay gần thẳng đứng**

Thêm `initial_position` hint vào `inverse_kinematics_frame()` để solver bắt đầu từ solution trước:

Trong `_solve_arm()`, thêm state tracking:
```python
# Trước vòng lặp: self._prev_angles_l = np.zeros(len(chain.links))
ik_angles = chain.inverse_kinematics_frame(
    target_matrix,
    initial_position=self._prev_angles_l,  # warm start
    orientation_mode=None,
)
self._prev_angles_l = ik_angles
```

- [ ] **Step 4: Commit nếu có tune**

```bash
git add gesture_joint/ik_joint_mapper.py
git commit -m "fix: tune IK solver stability — warm start and arm length"
```

---

## Task 6: Cleanup — xoá JointMapper cũ (optional)

**Files:**
- Modify: `gesture_joint/joint_mapper.py`

> Chỉ làm task này sau khi IK đã hoạt động tốt.

- [ ] **Step 1: Xoá class JointMapper khỏi `joint_mapper.py`, giữ JointAngles**

Xoá toàn bộ class `JointMapper` và các import không cần (`yaml`, `LM`, `PoseResult`). Chỉ giữ:

```python
from __future__ import annotations
import math
from dataclasses import dataclass
import numpy as np


@dataclass
class JointAngles:
    l_shoulder_pitch: float = 0.0
    l_shoulder_roll:  float = -1.570
    l_elbow_pitch:    float = 0.0
    l_elbow_yaw:      float = 0.0
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570
    r_elbow_pitch:    float = 0.0
    r_elbow_yaw:      float = 0.0
    valid:            bool  = False
```

- [ ] **Step 2: Chạy toàn bộ tests**

```bash
python -m pytest tests/ -q
```

Expected: tất cả pass (không còn test nào import JointMapper cũ).

- [ ] **Step 3: Commit**

```bash
git add gesture_joint/joint_mapper.py
git commit -m "refactor: remove old geometric JointMapper, keep JointAngles dataclass"
```

---

## Self-Review

- **Spec coverage:** IK solver ✓, frame conversion MP→URDF ✓, scale ✓, elbow_yaw giữ nguyên ✓, safe limits ✓, wire vào pipeline ✓
- **Placeholder scan:** Không có TBD
- **Type consistency:** `IKJointMapper.from_config(limits_path, urdf_path)` dùng nhất quán qua tất cả tasks
- **Frame conversion:** MP → URDF mapping cần xác nhận thực tế (Task 5), có thể cần điều chỉnh nếu robot xoay sai chiều
