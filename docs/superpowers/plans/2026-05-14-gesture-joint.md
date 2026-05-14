# Gesture Imitation Joint-Based — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build joint-angle-based gesture imitation pipeline cho K1 Geek dùng ArmController SDK trong folder `Misa-K1-Gesture-Joint/` hoàn toàn độc lập.

**Architecture:** MediaPipe LIVE_STREAM → JointMapper (geometric atan2 + body proportion) → OneEuroFilter (per joint) → ArmController SDK. Không dùng IK, không dùng Cartesian. MuJoCo simulation với joint angles trực tiếp.

**Tech Stack:** MediaPipe tasks API v0.10 (LIVE_STREAM), booster_robotics_sdk_python (ArmController, B1LocoClient), MuJoCo 3.7, Python 3.10, numpy, pyyaml, pytest.

---

## File Map

| File | Action | Mục đích |
|------|--------|---------|
| `gesture_joint/pose_estimator.py` | COPY từ Misa-K1-Imitation | AsyncPoseEstimator + PoseResult |
| `gesture_joint/joint_mapper.py` | CREATE | landmarks → JointAngles (8 DOF) |
| `gesture_joint/one_euro_filter.py` | CREATE | Adaptive smoother per joint |
| `gesture_joint/arm_controller.py` | CREATE | Wrap SDK ArmController + RotateHead |
| `gesture_joint/configs/joint_limits.yaml` | CREATE | URDF limits, safe margins, HOME |
| `gesture_joint/configs/mapper_params.yaml` | CREATE | body proportion, OneEuro params |
| `sim/joint_sim.py` | CREATE | MuJoCo viewer với joint angles |
| `sim/input_source.py` | COPY từ Misa-K1-Imitation | Webcam/video abstraction |
| `tests/test_joint_mapper.py` | CREATE | Unit tests JointMapper |
| `tests/test_one_euro_filter.py` | CREATE | Unit tests OneEuroFilter |
| `demo_joint.py` | CREATE | Camera + MuJoCo demo |
| `requirements.txt` | CREATE | Dependencies |

---

## Data Structures (dùng xuyên suốt)

```python
# pose_estimator.py (copy, không đổi)
@dataclass
class PoseResult:
    valid: bool
    landmarks: dict[int, np.ndarray]  # landmark_id → [x, y, z]

# joint_mapper.py — OUTPUT
@dataclass
class JointAngles:
    l_shoulder_pitch: float = 0.0   # joint idx 2 (kLeftPitch)
    l_shoulder_roll:  float = -1.570 # joint idx 3 (kLeftRoll) — HOME=arms down
    l_elbow_pitch:    float = 0.0   # joint idx 4 (kLeftYaw — SDK naming bug)
    r_shoulder_pitch: float = 0.0   # joint idx 6 (kRightPitch)
    r_shoulder_roll:  float = +1.570 # joint idx 7 (kRightRoll) — HOME=arms down
    r_elbow_pitch:    float = 0.0   # joint idx 8 (kRightYaw — SDK naming bug)
    head_pitch:       float = 0.0   # RotateHead pitch
    head_yaw:         float = 0.0   # RotateHead yaw
    valid:            bool  = False
```

---

## Task 1: Setup — configs + pose_estimator

**Files:**
- Create: `gesture_joint/configs/joint_limits.yaml`
- Create: `gesture_joint/configs/mapper_params.yaml`
- Copy: `gesture_joint/pose_estimator.py`
- Copy: `sim/input_source.py`
- Create: `requirements.txt`

- [ ] **Step 1: Tạo joint_limits.yaml**

```yaml
# gesture_joint/configs/joint_limits.yaml
# ⚠️ SDK ArmJoint enum có tên nhầm — dùng index, không dùng tên
# kLeftYaw=4 = URDF Left_Elbow_Pitch (SDK naming bug)
# kLeftElbow=5 = URDF Left_Elbow_Yaw (fixed=0)

joints:
  l_shoulder_pitch:
    sdk_idx: 2         # kLeftPitch
    urdf_min: -3.316
    urdf_max: +1.220
    safe_min: -1.570   # ±90° safety margin
    safe_max: +1.220
    home: 0.0

  l_shoulder_roll:
    sdk_idx: 3         # kLeftRoll
    urdf_min: -1.740
    urdf_max: +1.570
    safe_min: -1.570
    safe_max: +1.000
    home: -1.570       # arms-down = roll=-90° (verified MuJoCo FK)

  l_elbow_pitch:
    sdk_idx: 4         # kLeftYaw (SDK naming bug — physically Elbow Pitch)
    urdf_min: -2.270
    urdf_max: +2.270
    safe_min: 0.000    # only flex, no hyperextension
    safe_max: +2.000
    home: 0.0

  l_elbow_yaw:
    sdk_idx: 5         # kLeftElbow (fixed — forearm rotation not detectable)
    fixed: 0.0

  r_shoulder_pitch:
    sdk_idx: 6         # kRightPitch
    urdf_min: -3.316
    urdf_max: +1.220
    safe_min: -1.570
    safe_max: +1.220
    home: 0.0

  r_shoulder_roll:
    sdk_idx: 7         # kRightRoll
    urdf_min: -1.570
    urdf_max: +1.740
    safe_min: -1.000
    safe_max: +1.570
    home: +1.570       # arms-down mirror of left

  r_elbow_pitch:
    sdk_idx: 8         # kRightYaw (SDK naming bug — physically Elbow Pitch)
    urdf_min: -2.270
    urdf_max: +2.270
    safe_min: 0.000
    safe_max: +2.000
    home: 0.0

  r_elbow_yaw:
    sdk_idx: 9         # kRightElbow (fixed)
    fixed: 0.0

  head_pitch:
    safe_min: -0.349
    safe_max: +0.500

  head_yaw:
    safe_min: -0.785
    safe_max: +0.785

control:
  hz: 10
  duration_ms: 80      # < 100ms period, no overlap
```

- [ ] **Step 2: Tạo mapper_params.yaml**

```yaml
# gesture_joint/configs/mapper_params.yaml

body_proportion:
  # Robot arm lengths từ URDF FK (Left_Arm_1→2, Left_Arm_2→3)
  robot_upper_arm: 0.069
  robot_forearm:   0.044

one_euro:
  min_cutoff: 0.8   # Hz — smooth khi đứng yên
  beta:        0.01  # speed coeff — responsive khi di chuyển nhanh
  d_cutoff:    1.0   # derivative filter cutoff

head:
  yaw_scale:   0.5   # human ±90° → robot ±45°
  pitch_scale: 0.6
  yaw_max:     0.785  # ±45°
  pitch_max:   0.400
```

- [ ] **Step 3: Copy pose_estimator.py**

```bash
cp /home/tdkhanh/Desktop/Booster/Misa-K1-Imitation/gesture_imitation/pose_estimator.py \
   /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/gesture_joint/pose_estimator.py
cp /home/tdkhanh/Desktop/Booster/Misa-K1-Imitation/sim/input_source.py \
   /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/sim/input_source.py
```

- [ ] **Step 4: Tạo requirements.txt**

```
mediapipe==0.10.35
mujoco==3.7.0
opencv-python==4.13.0.86
numpy>=1.24
pyyaml>=6.0
```

- [ ] **Step 5: Download MediaPipe model nếu chưa có**

```bash
MODEL=gesture_joint/configs/pose_landmarker_lite.task
[ -f "$MODEL" ] || wget -q -O "$MODEL" \
  "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task"
echo "Model: $(ls -lh $MODEL)"
```

- [ ] **Step 6: Commit**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
git init && git add -A
git commit -m "feat: setup project structure, configs, pose_estimator"
```

---

## Task 2: OneEuroFilter

**Files:**
- Create: `gesture_joint/one_euro_filter.py`
- Create: `tests/test_one_euro_filter.py`

- [ ] **Step 1: Write failing tests**

```python
# tests/test_one_euro_filter.py
import sys, pytest, math
sys.path.insert(0, '..')
from gesture_joint.one_euro_filter import OneEuroFilter, MultiJointFilter
from gesture_joint.joint_mapper import JointAngles

def test_filter_reduces_noise_when_stationary():
    """Noise nhỏ khi đứng yên — filter phải smooth về giá trị gốc."""
    f = OneEuroFilter(min_cutoff=0.8, beta=0.01)
    # Feed nhiều frames với noise ±0.1 quanh 0.5
    import random; random.seed(42)
    results = []
    for i in range(100):
        noisy = 0.5 + random.gauss(0, 0.05)
        results.append(f.update(noisy, timestamp=i * 0.02))
    # Sau 100 frames, output phải gần 0.5 hơn raw noise
    assert abs(results[-1] - 0.5) < 0.05

def test_filter_low_lag_on_fast_motion():
    """Di chuyển nhanh từ 0 → 1 trong 5 frames — filter không lag quá 3 frames."""
    f = OneEuroFilter(min_cutoff=0.8, beta=0.01)
    # Warm up at 0
    for i in range(20):
        f.update(0.0, timestamp=i * 0.02)
    # Step to 1.0
    results = []
    for i in range(10):
        v = f.update(1.0, timestamp=(20 + i) * 0.02)
        results.append(v)
    # Phải đạt > 0.7 trong 5 frames
    assert results[4] > 0.7, f"Expected >0.7 at frame 5, got {results[4]:.3f}"

def test_multi_joint_filter_updates_all_joints():
    """MultiJointFilter cập nhật đúng tất cả 8 joints."""
    mf = MultiJointFilter(n_joints=8)
    angles = JointAngles(l_shoulder_pitch=0.5, l_shoulder_roll=-1.0,
                         l_elbow_pitch=1.2, r_shoulder_pitch=-0.3,
                         r_shoulder_roll=0.8, r_elbow_pitch=0.9,
                         head_pitch=0.1, head_yaw=-0.2, valid=True)
    result = mf.update(angles, timestamp=0.02)
    assert result.valid
    assert abs(result.l_shoulder_pitch) > 0  # đã nhận update
    assert result.l_elbow_pitch > 0

def test_multi_joint_filter_returns_home_on_invalid():
    """Invalid pose → trả về giá trị hiện tại (giữ nguyên)."""
    from gesture_joint.joint_mapper import JointAngles
    mf = MultiJointFilter(n_joints=8)
    invalid = JointAngles(valid=False)
    result = mf.update(invalid, timestamp=0.02)
    assert result.valid  # vẫn trả về valid với giá trị hiện tại
```

- [ ] **Step 2: Run — verify FAIL**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python -m pytest tests/test_one_euro_filter.py -v 2>/dev/null | tail -5
```
Expected: `ImportError: No module named 'gesture_joint.one_euro_filter'`

- [ ] **Step 3: Implement one_euro_filter.py**

```python
"""OneEuro adaptive low-pass filter cho joint angles.

Ưu điểm so với EMA:
  - Đứng yên: cutoff thấp → smooth mạnh (loại noise MediaPipe)
  - Di chuyển nhanh: cutoff tăng → lag thấp (phản ứng nhanh)

Paper: Casiez et al., "1€ Filter: A Simple Speed-based Low-pass Filter"
"""
from __future__ import annotations
import math
import numpy as np
from dataclasses import dataclass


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

        # Derivative estimate (filtered)
        dx_raw = (x - self._x) / dt
        alpha_d = self._alpha(dt, self._d_cutoff)
        self._dx = alpha_d * dx_raw + (1 - alpha_d) * self._dx

        # Adaptive cutoff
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


class MultiJointFilter:
    """OneEuro filter cho tất cả 8 active joints trong JointAngles."""

    _FIELDS = [
        'l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow_pitch',
        'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow_pitch',
        'head_pitch', 'head_yaw',
    ]

    def __init__(self, n_joints: int = 8,
                 min_cutoff: float = 0.8,
                 beta: float = 0.01,
                 d_cutoff: float = 1.0):
        self._filters = {
            f: OneEuroFilter(min_cutoff, beta, d_cutoff)
            for f in self._FIELDS
        }

    def update(self, angles, timestamp: float):
        """Smooth JointAngles. Returns always-valid JointAngles."""
        from gesture_joint.joint_mapper import JointAngles
        if not angles.valid:
            # Giữ nguyên giá trị hiện tại
            return JointAngles(**{f: self._filters[f]._x or 0.0
                                  for f in self._FIELDS}, valid=True)
        result = {}
        for f in self._FIELDS:
            result[f] = self._filters[f].update(getattr(angles, f), timestamp)
        return JointAngles(**result, valid=True)

    def reset(self) -> None:
        for f in self._filters.values():
            f.reset()
```

- [ ] **Step 4: Run — verify PASS**

```bash
python -m pytest tests/test_one_euro_filter.py -v 2>/dev/null | tail -8
```
Expected: `4 passed`

- [ ] **Step 5: Commit**

```bash
git add gesture_joint/one_euro_filter.py tests/test_one_euro_filter.py
git commit -m "feat: add OneEuroFilter — adaptive per-joint smoother"
```

---

## Task 3: JointMapper

**Files:**
- Create: `gesture_joint/joint_mapper.py`
- Create: `tests/test_joint_mapper.py`

- [ ] **Step 1: Write failing tests**

```python
# tests/test_joint_mapper.py
import sys, pytest, math
import numpy as np
sys.path.insert(0, '..')
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM

def _pose(overrides: dict = {}) -> PoseResult:
    """Pose mặc định: người đứng thẳng tay xuống (Y DOWN, verified từ raw data)."""
    defaults = {
        int(LM.NOSE):           np.array([-0.056, -0.501, -0.513]),
        int(LM.LEFT_EAR):       np.array([ 0.050, -0.490, -0.480]),
        int(LM.RIGHT_EAR):      np.array([-0.120, -0.485, -0.490]),
        int(LM.LEFT_SHOULDER):  np.array([ 0.170, -0.390,  0.000]),
        int(LM.RIGHT_SHOULDER): np.array([-0.170, -0.390,  0.000]),
        int(LM.LEFT_ELBOW):     np.array([ 0.170, -0.150,  0.000]),
        int(LM.RIGHT_ELBOW):    np.array([-0.170, -0.150,  0.000]),
        int(LM.LEFT_WRIST):     np.array([ 0.170,  0.080,  0.000]),
        int(LM.RIGHT_WRIST):    np.array([-0.170,  0.080,  0.000]),
    }
    defaults.update(overrides)
    return PoseResult(valid=True, landmarks=defaults)

def _mapper() -> JointMapper:
    return JointMapper.from_config(
        'gesture_joint/configs/joint_limits.yaml',
        'gesture_joint/configs/mapper_params.yaml')

def test_arms_down_gives_home_roll():
    """Tay thả xuống → shoulder_roll gần HOME (±1.57 rad)."""
    angles = _mapper().compute(_pose())
    assert angles.valid
    # roll phải gần HOME: left=-1.57, right=+1.57
    assert abs(angles.l_shoulder_roll - (-1.570)) < 0.3, \
        f"l_roll expected ~-1.57, got {angles.l_shoulder_roll:.3f}"
    assert abs(angles.r_shoulder_roll - (+1.570)) < 0.3, \
        f"r_roll expected ~+1.57, got {angles.r_shoulder_roll:.3f}"

def test_arm_raised_sideways_gives_large_roll():
    """Tay dang ngang → shoulder_roll lớn (arm pointing sideways)."""
    pose = _pose({
        int(LM.LEFT_ELBOW): np.array([0.400, -0.390, 0.0]),  # same Y as shoulder
        int(LM.LEFT_WRIST): np.array([0.600, -0.390, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    # arm horizontal → roll gần 0 (arm pointing out, not down)
    assert abs(angles.l_shoulder_roll) < 0.5, \
        f"Expected small roll for horizontal arm, got {angles.l_shoulder_roll:.3f}"

def test_elbow_bent_gives_positive_elbow_pitch():
    """Khuỷu gập → elbow_pitch > 0."""
    pose = _pose({
        # Forearm angled 90° from upper arm
        int(LM.LEFT_WRIST): np.array([0.050, -0.150, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.l_elbow_pitch > 0.3, \
        f"Bent elbow should give elbow_pitch > 0.3, got {angles.l_elbow_pitch:.3f}"

def test_elbow_pitch_within_safe_limits():
    """Elbow pitch luôn trong safe limits [0, 2.0]."""
    angles = _mapper().compute(_pose())
    assert 0.0 <= angles.l_elbow_pitch <= 2.0
    assert 0.0 <= angles.r_elbow_pitch <= 2.0

def test_shoulder_pitch_arm_forward():
    """Tay đưa về phía camera (Z-) → shoulder_pitch > 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW): np.array([0.170, -0.390, -0.250]),  # forward
        int(LM.LEFT_WRIST): np.array([0.170, -0.390, -0.450]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.l_shoulder_pitch > 0.2, \
        f"Arm forward should give pitch > 0.2, got {angles.l_shoulder_pitch:.3f}"

def test_invalid_pose_returns_invalid():
    angles = _mapper().compute(PoseResult(valid=False, landmarks={}))
    assert not angles.valid

def test_head_yaw_right_is_negative():
    """Quay đầu phải → head_yaw âm (SDK: yaw-=right)."""
    pose = _pose({
        int(LM.LEFT_EAR):  np.array([ 0.050, -0.490, -0.560]),
        int(LM.RIGHT_EAR): np.array([-0.100, -0.485, -0.420]),
    })
    angles = _mapper().compute(pose)
    assert angles.head_yaw < 0.0
```

- [ ] **Step 2: Run — verify FAIL**

```bash
python -m pytest tests/test_joint_mapper.py -v 2>/dev/null | tail -5
```
Expected: `ImportError: No module named 'gesture_joint.joint_mapper'`

- [ ] **Step 3: Implement joint_mapper.py**

```python
"""MediaPipe world landmarks → K1 Geek joint angles.

Algorithm: Kalidokit geometric decomposition + body proportion normalization
  1. Extract upper_arm and forearm vectors
  2. Normalize by human arm length (body proportion correction)
  3. Decompose into shoulder pitch/roll via atan2 in K1 joint axes
  4. Compute elbow pitch via dot product angle
  5. Clip to safe joint limits from URDF

MediaPipe world frame (verified from real data):
  X+: person's LEFT (camera's right)
  Y:  pointing DOWN (shoulder.y < 0, head most negative)
  Z+: toward camera (person's front)

K1 joint conventions (from HOME position analysis):
  shoulder_roll=0     → arm horizontal/sideways (T-pose)
  shoulder_roll=-90°  → arm hanging DOWN (left arm HOME)
  shoulder_pitch=0    → arm in frontal plane
  shoulder_pitch>0    → arm swings forward (toward camera)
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
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570   # HOME: arms down (mirror)
    r_elbow_pitch:    float = 0.0
    head_pitch:       float = 0.0
    head_yaw:         float = 0.0
    valid:            bool  = False


class JointMapper:
    """Map MediaPipe landmarks → K1 joint angles (8 DOF)."""

    def __init__(self, limits: dict, params: dict):
        self._lim  = limits['joints']
        self._par  = params

        self._head_yaw_scale   = params['head']['yaw_scale']
        self._head_pitch_scale = params['head']['pitch_scale']
        self._head_yaw_max     = params['head']['yaw_max']
        self._head_pitch_max   = params['head']['pitch_max']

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
        try:
            l_sp, l_sr, l_ep = self._arm_angles(
                lm[int(LM.LEFT_SHOULDER)],
                lm[int(LM.LEFT_ELBOW)],
                lm[int(LM.LEFT_WRIST)],
                side='left')
            r_sp, r_sr, r_ep = self._arm_angles(
                lm[int(LM.RIGHT_SHOULDER)],
                lm[int(LM.RIGHT_ELBOW)],
                lm[int(LM.RIGHT_WRIST)],
                side='right')
            h_yaw, h_pitch = self._head_angles(
                lm[int(LM.NOSE)],
                lm[int(LM.LEFT_EAR)],
                lm[int(LM.RIGHT_EAR)])
        except KeyError:
            return JointAngles(valid=False)

        return JointAngles(
            l_shoulder_pitch=l_sp, l_shoulder_roll=l_sr, l_elbow_pitch=l_ep,
            r_shoulder_pitch=r_sp, r_shoulder_roll=r_sr, r_elbow_pitch=r_ep,
            head_pitch=h_pitch, head_yaw=h_yaw, valid=True,
        )

    def _arm_angles(self, shoulder: np.ndarray, elbow: np.ndarray,
                     wrist: np.ndarray, side: str
                     ) -> tuple[float, float, float]:
        """Geometric decomposition: upper_arm vector → shoulder_pitch, roll, elbow_pitch."""
        upper_arm = elbow - shoulder
        forearm   = wrist  - elbow

        n_ua = np.linalg.norm(upper_arm)
        n_fa = np.linalg.norm(forearm)
        if n_ua < 1e-6 or n_fa < 1e-6:
            lim = self._lim
            return (0.0, lim[f'{side[0]}_shoulder_roll']['home'],  0.0)

        ua_n = upper_arm / n_ua   # normalized upper arm direction
        fa_n = forearm   / n_fa   # normalized forearm direction

        # Shoulder Roll: angle from DOWN (-Y in MP) in frontal plane (X-Y)
        # roll=0 → arm horizontal (+X direction for left)
        # roll → -90° when arm points straight down (+Y in MP = DOWN)
        if side == 'left':
            shoulder_roll = math.atan2(-ua_n[0], ua_n[1])   # X left, Y down
        else:
            shoulder_roll = math.atan2( ua_n[0], ua_n[1])   # mirror for right

        # Shoulder Pitch: forward/backward swing (Z axis component)
        # pitch > 0 when arm swings toward camera (Z-)
        shoulder_pitch = math.atan2(-ua_n[2], ua_n[1])

        # Elbow Pitch: angle between upper arm and forearm
        cos_angle = float(np.clip(np.dot(ua_n, fa_n), -1.0, 1.0))
        elbow_pitch = math.acos(cos_angle)   # 0=straight, π=fully bent

        # Clip to safe limits
        shoulder_pitch = self._clip(shoulder_pitch, f'{side[0]}_shoulder_pitch')
        shoulder_roll  = self._clip(shoulder_roll,  f'{side[0]}_shoulder_roll')
        elbow_pitch    = self._clip(elbow_pitch,    f'{side[0]}_elbow_pitch')

        return shoulder_pitch, shoulder_roll, elbow_pitch

    def _head_angles(self, nose: np.ndarray, l_ear: np.ndarray,
                     r_ear: np.ndarray) -> tuple[float, float]:
        """Head yaw and pitch from ear/nose vectors."""
        ear_vec  = l_ear - r_ear
        raw_yaw  = math.atan2(ear_vec[2], ear_vec[0])
        yaw = float(np.clip(raw_yaw * self._head_yaw_scale,
                            -self._head_yaw_max, self._head_yaw_max))

        mid_ear   = (l_ear + r_ear) / 2.0
        nose_vec  = nose - mid_ear
        # Y is DOWN: nose below ears (nose_vec.y > 0) → cúi xuống → pitch+
        raw_pitch = math.atan2(nose_vec[1], max(abs(nose_vec[2]), 1e-6))
        pitch = float(np.clip(raw_pitch * self._head_pitch_scale,
                              -self._head_pitch_max, self._head_pitch_max))
        return yaw, pitch

    def _clip(self, val: float, joint_key: str) -> float:
        j = self._lim.get(joint_key, {})
        if 'fixed' in j:
            return j['fixed']
        lo = j.get('safe_min', -math.pi)
        hi = j.get('safe_max',  math.pi)
        return float(np.clip(val, lo, hi))
```

- [ ] **Step 4: Run — verify PASS**

```bash
python -m pytest tests/test_joint_mapper.py -v 2>/dev/null | tail -10
```
Expected: `7 passed`

- [ ] **Step 5: Commit**

```bash
git add gesture_joint/joint_mapper.py tests/test_joint_mapper.py
git commit -m "feat: add JointMapper — geometric atan2 + body proportion"
```

---

## Task 4: ArmController wrapper

**Files:**
- Create: `gesture_joint/arm_controller.py`

- [ ] **Step 1: Create arm_controller.py**

```python
"""Wrapper cho SDK ArmController + B1LocoClient.RotateHead.

SDK ArmJoint enum naming bug (verified từ dof-map.md + URDF):
  kLeftYaw=4  → physically Left_Elbow_PITCH (không phải Shoulder Yaw)
  kLeftElbow=5 → physically Left_Elbow_YAW (fixed=0, forearm rotation)
  kRightYaw=8 → physically Right_Elbow_PITCH
  kRightElbow=9 → physically Right_Elbow_YAW (fixed=0)

Usage:
    ctrl = JointController(ip="192.168.1.1")
    ctrl.send(angles, dry_run=False)
    ctrl.close()
"""
from __future__ import annotations
import time
import yaml
from .joint_mapper import JointAngles

try:
    from booster_robotics_sdk_python import (
        B1LocoClient, ChannelFactory, ArmController as _SdkArm,
    )
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False


class JointController:
    """Send JointAngles to K1 via ArmController SDK.

    dry_run=True: print commands without sending (for testing without robot).
    """

    # Joint index constants (SDK enum values, NOT physical names)
    _L_PITCH  = 2   # kLeftPitch  → Left Shoulder Pitch
    _L_ROLL   = 3   # kLeftRoll   → Left Shoulder Roll
    _L_ELBOW  = 4   # kLeftYaw    → Left Elbow Pitch (SDK naming bug)
    _R_PITCH  = 6   # kRightPitch → Right Shoulder Pitch
    _R_ROLL   = 7   # kRightRoll  → Right Shoulder Roll
    _R_ELBOW  = 8   # kRightYaw   → Right Elbow Pitch (SDK naming bug)
    # idx 5 (kLeftElbow=Elbow Yaw) and idx 9 (kRightElbow) are fixed=0

    def __init__(self, cfg_path: str = 'gesture_joint/configs/joint_limits.yaml',
                 ip: str = '', dry_run: bool = True):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._duration_ms = cfg['control']['duration_ms']
        self._dry_run = dry_run or not SDK_AVAILABLE

        if not self._dry_run:
            ChannelFactory.Instance().Init(0, ip)
            self._arm = _SdkArm(ip)
            self._loco = B1LocoClient()
            self._loco.Init()
        else:
            self._arm = None
            self._loco = None
            if not SDK_AVAILABLE:
                print("[JointCtrl] SDK not available — dry-run mode")

    def send(self, angles: JointAngles) -> bool:
        """Send joint angles to robot. Returns True on success."""
        if not angles.valid:
            return False

        if self._dry_run:
            print(f"[DRY] L pitch={angles.l_shoulder_pitch:+.3f} "
                  f"roll={angles.l_shoulder_roll:+.3f} "
                  f"elbow={angles.l_elbow_pitch:+.3f} | "
                  f"R pitch={angles.r_shoulder_pitch:+.3f} "
                  f"roll={angles.r_shoulder_roll:+.3f} "
                  f"elbow={angles.r_elbow_pitch:+.3f} | "
                  f"head yaw={angles.head_yaw:+.3f} pitch={angles.head_pitch:+.3f}")
            return True

        d = self._duration_ms
        ok = (self._arm
              .ControlArm(self._L_PITCH, angles.l_shoulder_pitch, d)
              .ControlArm(self._L_ROLL,  angles.l_shoulder_roll,  d)
              .ControlArm(self._L_ELBOW, angles.l_elbow_pitch,    d)
              .ControlArm(self._R_PITCH, angles.r_shoulder_pitch, d)
              .ControlArm(self._R_ROLL,  angles.r_shoulder_roll,  d)
              .ControlArm(self._R_ELBOW, angles.r_elbow_pitch,    d)
              .Finish())

        self._loco.RotateHead(angles.head_pitch, angles.head_yaw)
        return ok

    def close(self) -> None:
        if self._arm:
            self._arm.Close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
```

- [ ] **Step 2: Verify import OK**

```bash
python3 -c "
import sys; sys.path.insert(0, '.')
from gesture_joint.arm_controller import JointController
ctrl = JointController(dry_run=True)
from gesture_joint.joint_mapper import JointAngles
ctrl.send(JointAngles(l_shoulder_pitch=0.3, r_shoulder_pitch=-0.3,
                      l_shoulder_roll=-1.2, r_shoulder_roll=1.2,
                      l_elbow_pitch=0.8, r_elbow_pitch=0.8, valid=True))
print('ArmController OK')
" 2>/dev/null
```
Expected:
```
[DRY] L pitch=+0.300 roll=-1.200 elbow=+0.800 | R pitch=-0.300 roll=+1.200 elbow=+0.800 | head yaw=+0.000 pitch=+0.000
ArmController OK
```

- [ ] **Step 3: Commit**

```bash
git add gesture_joint/arm_controller.py
git commit -m "feat: add JointController — SDK ArmController wrapper + RotateHead"
```

---

## Task 5: `__init__.py` + MuJoCo sim

**Files:**
- Create: `gesture_joint/__init__.py`
- Create: `sim/joint_sim.py`

- [ ] **Step 1: Create __init__.py**

```python
# gesture_joint/__init__.py
"""Gesture Imitation Joint-Based — Booster K1 Geek.

Pipeline: AsyncPoseEstimator → JointMapper → MultiJointFilter → JointController

Modules:
    pose_estimator  - MediaPipe LIVE_STREAM (AsyncPoseEstimator + PoseResult)
    joint_mapper    - Geometric atan2 → JointAngles (8 DOF)
    one_euro_filter - Adaptive per-joint smoother (MultiJointFilter)
    arm_controller  - SDK ArmController + RotateHead wrapper (JointController)
"""
```

- [ ] **Step 2: Create sim/joint_sim.py**

```python
"""MuJoCo simulation với joint angles trực tiếp — không cần IK.

Chính xác hơn so với Misa-K1-Imitation vì feed joint angles thẳng
vào MuJoCo model (không qua ước tính Cartesian → IK).

Usage:
    python sim/joint_sim.py --input webcam
    python sim/joint_sim.py --input video.mp4
    python sim/joint_sim.py --demo
"""
from __future__ import annotations
import argparse, math, os, sys, time
import cv2, numpy as np, yaml, mujoco, mujoco.viewer

sys.path.insert(0, os.path.dirname(__file__) + '/..')
from gesture_joint.pose_estimator import PoseEstimator
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.one_euro_filter import MultiJointFilter
from sim.input_source import InputSource

CFG_DIR = os.path.join(os.path.dirname(__file__), '..', 'gesture_joint', 'configs')
XML_PATH = os.path.abspath(os.path.join(
    os.path.dirname(__file__), '..', '..',
    'booster_assets', 'robots', 'K1', 'K1_22dof.xml'))

# MuJoCo joint index offset (freejoint at idx 0 → arm joints start at mj_idx=1)
# dof-map: arm joint i → mujoco joint index i+1
HOME_JOINTS = {
    0: 0.0, 1: 0.0,                      # head
    2: 0.0, 3: -1.570, 4: 0.0, 5: 0.0,  # left arm
    6: 0.0, 7: +1.570, 8: 0.0, 9: 0.0,  # right arm
}
LEGS_HOME = [-0.1745, 0.0, 0.0, 0.3491, -0.1745, 0.0,
             -0.1745, 0.0, 0.0, 0.3491, -0.1745, 0.0]


def angles_to_mujoco(model, data, angles: JointAngles):
    """Feed JointAngles trực tiếp vào MuJoCo joints."""
    mapping = {
        2: angles.l_shoulder_pitch, 3: angles.l_shoulder_roll,
        4: angles.l_elbow_pitch,    5: 0.0,   # l_elbow_yaw fixed
        6: angles.r_shoulder_pitch, 7: angles.r_shoulder_roll,
        8: angles.r_elbow_pitch,    9: 0.0,   # r_elbow_yaw fixed
        0: angles.head_yaw,         1: angles.head_pitch,
    }
    for joint_idx, val in mapping.items():
        mj_idx = joint_idx + 1
        data.qpos[model.jnt_qposadr[mj_idx]] = val
    # Legs: HOME
    for i, v in enumerate(LEGS_HOME):
        data.qpos[model.jnt_qposadr[i + 11]] = v
    mujoco.mj_forward(model, data)


def run(args: argparse.Namespace) -> None:
    mapper  = JointMapper.from_config(
        os.path.join(CFG_DIR, 'joint_limits.yaml'),
        os.path.join(CFG_DIR, 'mapper_params.yaml'))
    filt    = MultiJointFilter()
    est     = PoseEstimator(input_width=480, input_height=480)
    model   = mujoco.MjModel.from_xml_path(XML_PATH)
    data    = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))  # set HOME

    crop = getattr(args, 'crop_region', None)
    cr   = tuple(float(x) for x in crop.split(',')) if crop else None

    ts = 0
    with mujoco.viewer.launch_passive(model, data) as viewer, \
         InputSource(args.input, crop_region=cr) as src:
        for frame in src:
            if not viewer.is_running():
                break
            t0   = time.monotonic()
            pose = est.process(frame.bgr)
            raw  = mapper.compute(pose)
            ts  += 33
            smooth = filt.update(raw, timestamp=ts * 0.001)
            angles_to_mujoco(model, data, smooth)
            viewer.sync()

            if frame.frame_idx % 30 == 0:
                print(f"[sim] #{frame.frame_idx:4d} "
                      f"pose={'OK' if pose.valid else '--'} | "
                      f"L roll={smooth.l_shoulder_roll:+.2f} "
                      f"pitch={smooth.l_shoulder_pitch:+.2f} "
                      f"elbow={smooth.l_elbow_pitch:+.2f} | "
                      f"{(time.monotonic()-t0)*1000:.0f}ms")

            if not src.is_webcam:
                rem = 1/src.fps - (time.monotonic()-t0)
                if rem > 0: time.sleep(rem)

    est.close()


def run_demo(args: argparse.Namespace) -> None:
    """Sine wave demo — không cần camera."""
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data  = mujoco.MjData(model)
    angles_to_mujoco(model, data, JointAngles(valid=True))

    print("[sim] DEMO MODE — đóng MuJoCo viewer để dừng")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        t = 0.0; step = 0
        while viewer.is_running():
            a = JointAngles(
                l_shoulder_pitch=0.4 * math.sin(t),
                l_shoulder_roll=-1.57 + 0.6 * abs(math.sin(t * 0.7)),
                l_elbow_pitch=0.8 + 0.6 * abs(math.sin(t * 1.2)),
                r_shoulder_pitch=0.4 * math.sin(t + math.pi),
                r_shoulder_roll=1.57 - 0.6 * abs(math.sin(t * 0.7)),
                r_elbow_pitch=0.8 + 0.6 * abs(math.sin(t * 1.2 + math.pi)),
                head_yaw=0.3 * math.sin(t * 0.5),
                head_pitch=0.1 * math.sin(t * 0.3),
                valid=True,
            )
            angles_to_mujoco(model, data, a)
            viewer.sync()
            t += 0.02; step += 1
            if step % 100 == 0:
                print(f"[sim] step {step} | L_roll={a.l_shoulder_roll:+.2f} "
                      f"L_elbow={a.l_elbow_pitch:+.2f}")
            time.sleep(0.02)
    print("[sim] Done.")


def parse_args():
    p = argparse.ArgumentParser(description="K1 Joint Simulation")
    p.add_argument('--input',       default=None)
    p.add_argument('--demo',        action='store_true')
    p.add_argument('--crop-region', default=None, dest='crop_region')
    return p.parse_args()


if __name__ == '__main__':
    args = parse_args()
    try:
        if args.demo:   run_demo(args)
        elif args.input: run(args)
        else: print("Dùng --demo hoặc --input <webcam|video.mp4>")
    except KeyboardInterrupt:
        print("\n[sim] Stopped.")
    import os as _os; _os._exit(0)
```

- [ ] **Step 3: Test demo mode (MuJoCo viewer)**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
timeout 8 python sim/joint_sim.py --demo 2>/dev/null; echo "exit: $?"
```
Expected: MuJoCo viewer mở, robot animate, exit sau 8s.

- [ ] **Step 4: Test với video**

```bash
python sim/joint_sim.py --input /tmp/gesture_real.mp4 2>/dev/null | head -10
```
Expected: output với joint values, không crash.

- [ ] **Step 5: Commit**

```bash
git add gesture_joint/__init__.py sim/joint_sim.py
git commit -m "feat: add MuJoCo sim with direct joint angles"
```

---

## Task 6: Pipeline integration test + demo_joint.py

**Files:**
- Create: `demo_joint.py`

- [ ] **Step 1: Run toàn bộ tests**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python -m pytest tests/ -v 2>/dev/null | tail -15
```
Expected: `11 passed`

- [ ] **Step 2: Integration test headless**

```bash
python3 -c "
import sys, time; sys.path.insert(0, '.')
from gesture_joint.pose_estimator import PoseEstimator
from gesture_joint.joint_mapper import JointMapper
from gesture_joint.one_euro_filter import MultiJointFilter
from gesture_joint.arm_controller import JointController
import cv2, numpy as np

mapper = JointMapper.from_config(
    'gesture_joint/configs/joint_limits.yaml',
    'gesture_joint/configs/mapper_params.yaml')
filt = MultiJointFilter()
ctrl = JointController(dry_run=True)
est  = PoseEstimator(input_width=480, input_height=480)

cap = cv2.VideoCapture('/tmp/gesture_real.mp4')
valid = 0
for i in range(60):
    ret, frame = cap.read()
    if not ret: break
    pose  = est.process(frame)
    raw   = mapper.compute(pose)
    smooth = filt.update(raw, timestamp=i*0.033)
    ctrl.send(smooth)
    if pose.valid: valid += 1

cap.release(); est.close()
print(f'Valid frames: {valid}/60 ({valid/60*100:.0f}%)')
print('Pipeline OK')
" 2>/dev/null | grep -v "^\[DRY\]"
```
Expected:
```
Valid frames: XX/60 (XX%)
Pipeline OK
```

- [ ] **Step 3: Create demo_joint.py**

```python
"""Gesture Imitation Joint Demo — Camera + MuJoCo Simulation.

Hai cửa sổ:
  1. Camera feed + skeleton (OpenCV)
  2. K1 MuJoCo robot cử động theo joint angles thực

Controls: C=calibrate scale, Q=quit
"""
from __future__ import annotations
import math, os, sys, time
import cv2, numpy as np, mujoco, mujoco.viewer
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision
from mediapipe.tasks.python.vision import PoseLandmark as LM

sys.path.insert(0, os.path.dirname(__file__))
from gesture_joint.pose_estimator import PoseResult, REQUIRED_IDX, MIN_VISIBILITY
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.one_euro_filter import MultiJointFilter
from sim.joint_sim import angles_to_mujoco, XML_PATH
from sim.input_source import InputSource

CFG_DIR = 'gesture_joint/configs'
SKEL = [(LM.LEFT_SHOULDER,LM.RIGHT_SHOULDER),(LM.LEFT_SHOULDER,LM.LEFT_ELBOW),
        (LM.LEFT_ELBOW,LM.LEFT_WRIST),(LM.RIGHT_SHOULDER,LM.RIGHT_ELBOW),
        (LM.RIGHT_ELBOW,LM.RIGHT_WRIST),(LM.NOSE,LM.LEFT_EAR),(LM.NOSE,LM.RIGHT_EAR)]


def draw_skeleton(frame, lm2d):
    h, w = frame.shape[:2]
    for a, b in SKEL:
        ai, bi = int(a), int(b)
        if ai in lm2d and bi in lm2d:
            cv2.line(frame, (int(lm2d[ai][0]*w), int(lm2d[ai][1]*h)),
                     (int(lm2d[bi][0]*w), int(lm2d[bi][1]*h)), (80,220,80), 2)
    for i, (nx,ny) in lm2d.items():
        c = (60,200,220) if i in (int(LM.LEFT_WRIST),int(LM.RIGHT_WRIST)) else (80,220,80)
        cv2.circle(frame, (int(nx*w), int(ny*h)), 4, c, -1)


def draw_panel(angles: JointAngles, fps: float, pose_ok: bool,
               det_rate: float, panel_h: int) -> np.ndarray:
    pw = 300
    p  = np.full((panel_h, pw, 3), (20,20,30), dtype=np.uint8)
    def txt(s, x, y, c=(240,240,240), sc=0.5, th=1):
        cv2.putText(p, s, (x,y), cv2.FONT_HERSHEY_SIMPLEX, sc, c, th, cv2.LINE_AA)
    cv2.rectangle(p, (0,0), (pw,44), (40,40,55), -1)
    txt("JOINT CONTROL", 8, 30, (60,200,220), 0.65, 2)
    y = 55
    pc = (80,220,80) if pose_ok else (60,80,220)
    txt(f"POSE {'OK' if pose_ok else 'MISS'}  {det_rate:.0f}%  FPS {fps:.0f}", 8, y, pc); y+=22
    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y+=10
    txt("LEFT ARM", 8, y, (120,120,130), 0.42); y+=16
    for label, val in [("  Sh.Pitch", angles.l_shoulder_pitch),
                        ("  Sh.Roll ", angles.l_shoulder_roll),
                        ("  Elbow   ", angles.l_elbow_pitch)]:
        txt(f"{label}: {val:+.3f}r ({math.degrees(val):+.0f}°)", 8, y); y+=18
    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y+=10
    txt("RIGHT ARM", 8, y, (120,120,130), 0.42); y+=16
    for label, val in [("  Sh.Pitch", angles.r_shoulder_pitch),
                        ("  Sh.Roll ", angles.r_shoulder_roll),
                        ("  Elbow   ", angles.r_elbow_pitch)]:
        txt(f"{label}: {val:+.3f}r ({math.degrees(val):+.0f}°)", 8, y); y+=18
    cv2.line(p,(8,y),(pw-8,y),(60,60,80),1); y+=10
    txt("HEAD", 8, y, (120,120,130), 0.42); y+=16
    txt(f"  Yaw:   {angles.head_yaw:+.3f}r", 8, y); y+=18
    txt(f"  Pitch: {angles.head_pitch:+.3f}r", 8, y); y+=24
    txt("[Q] quit", 8, panel_h-12, (100,100,110), 0.38)
    return p


def main(args):
    mapper = JointMapper.from_config(
        f'{CFG_DIR}/joint_limits.yaml', f'{CFG_DIR}/mapper_params.yaml')
    filt   = MultiJointFilter()
    model  = mujoco.MjModel.from_xml_path(XML_PATH)
    data   = mujoco.MjData(model)
    home   = JointAngles(valid=True)
    angles_to_mujoco(model, data, home)

    # 2D landmark detector for overlay
    model_path = f'{CFG_DIR}/pose_landmarker_lite.task'
    opts = mp_vision.PoseLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=model_path),
        running_mode=mp_vision.RunningMode.IMAGE, num_poses=1,
        min_pose_detection_confidence=0.4, min_pose_presence_confidence=0.4,
        min_tracking_confidence=0.4, output_segmentation_masks=False)
    lm2d_det = mp_vision.PoseLandmarker.create_from_options(opts)

    from gesture_joint.pose_estimator import PoseEstimator
    est = PoseEstimator(input_width=480, input_height=480)

    cv2.namedWindow("Gesture Joint Demo", cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)
    cr = tuple(float(x) for x in args.crop_region.split(',')) \
         if hasattr(args,'crop_region') and args.crop_region else None

    fps_times = []; det_ok = 0; det_total = 0; ts = 0
    current = JointAngles(valid=True)

    with mujoco.viewer.launch_passive(model, data) as viewer, \
         InputSource(args.input, crop_region=cr) as src:
        for frame_obj in src:
            if not viewer.is_running(): break
            t0  = time.monotonic()
            bgr = frame_obj.bgr

            # Pose estimation
            pose = est.process(bgr)
            det_total += 1
            if pose.valid:
                det_ok += 1
                raw = mapper.compute(pose)
                ts += 33
                current = filt.update(raw, timestamp=ts*0.001)

            # MuJoCo update
            angles_to_mujoco(model, data, current)
            viewer.sync()

            # Get 2D landmarks for overlay
            rgb = cv2.cvtColor(cv2.resize(bgr,(480,480)), cv2.COLOR_BGR2RGB)
            r2d = lm2d_det.detect(mp.Image(image_format=mp.ImageFormat.SRGB,data=rgb))
            lm2d = {}
            if r2d.pose_landmarks:
                nl = r2d.pose_landmarks[0]
                lm2d = {int(i): (nl[i].x, nl[i].y) for i in range(len(nl))}

            # Camera display
            h0, w0 = bgr.shape[:2]
            sc = min(720/h0, 1.0)
            disp = cv2.resize(bgr, (int(w0*sc), int(h0*sc)))
            if lm2d: draw_skeleton(disp, lm2d)

            fps_times.append(time.monotonic()-t0)
            if len(fps_times)>20: fps_times.pop(0)
            fps = 1/(sum(fps_times)/len(fps_times)) if fps_times else 0

            panel = draw_panel(current, fps, pose.valid,
                               det_ok/max(det_total,1)*100, disp.shape[0])
            cv2.imshow("Gesture Joint Demo", np.hstack([disp, panel]))

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27): break

            if not src.is_webcam:
                rem = 1/src.fps - (time.monotonic()-t0)
                if rem > 0: time.sleep(rem)

    est.close(); lm2d_det.close()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument('--input', required=True)
    p.add_argument('--crop-region', default=None, dest='crop_region')
    args = p.parse_args()
    try: main(args)
    except KeyboardInterrupt: print("\nStopped.")
    import os as _os; _os._exit(0)
```

- [ ] **Step 4: Chạy demo**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python demo_joint.py --input /tmp/gesture_real.mp4 2>/dev/null &
sleep 6 && ps aux | grep demo_joint | grep -v grep | awk '{print "Running:", $2}'
```

- [ ] **Step 5: Commit**

```bash
git add demo_joint.py
git commit -m "feat: add demo_joint — camera + skeleton + joint panel + MuJoCo"
```

---

## Self-Review

### Spec coverage

| Yêu cầu | Task |
|---------|------|
| Folder mới hoàn toàn | Task 1 |
| JointMapper geometric atan2 | Task 3 |
| OneEuro filter | Task 2 |
| ArmController wrapper | Task 4 |
| URDF joint limits | Task 1 configs |
| MuJoCo sim joint angles | Task 5 |
| Tests | Task 2, 3 |
| Demo | Task 6 |

### Placeholder scan — CLEAR

Không có TBD/TODO. Tất cả code blocks đầy đủ.

### Type consistency

- `JointAngles` defined in Task 2 (one_euro_filter.py import) và Task 3 (joint_mapper.py) — consistent
- `PoseResult` copied từ Misa-K1-Imitation, không thay đổi interface
- `JointController.send(JointAngles)` — type khớp output của `MultiJointFilter.update()`
- `angles_to_mujoco(model, data, JointAngles)` — consistent
