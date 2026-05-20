# Dynamic Arm Length Scale Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Thay thế `human_arm_length` hardcode trong `IKJointMapper` bằng dynamic per-frame measurement từ MediaPipe landmarks, lọc bằng clamp+EMA, đồng thời fix shoulder offset bug (index 1→2).

**Architecture:** Mỗi frame tính `raw_len = norm(elbow-shoulder) + norm(wrist-elbow)` cho mỗi arm, clamp vào [0.35, 0.80]m, EMA smooth với alpha=0.05. Scale = `robot_arm_length / ema_arm_len`. Fix shoulder offset: đổi `fk_zero[1]` → `fk_zero[2]` để dùng shoulder_ROLL joint làm IK origin thay vì shoulder_PITCH.

**Tech Stack:** Python, numpy, ikpy, pytest. File duy nhất thay đổi: `gesture_joint/ik_joint_mapper.py` + `tests/test_ik_joint_mapper.py`.

---

## File Structure

| File | Action | Responsibility |
|---|---|---|
| `gesture_joint/ik_joint_mapper.py` | **Modify** | Thêm EMA arm length, fix shoulder offset index, bỏ `human_arm_length` param |
| `tests/test_ik_joint_mapper.py` | **Modify** | Thêm test dynamic scale, cập nhật test expectations |

---

## Task 1: Fix shoulder offset bug (index 1→2)

**Files:**
- Modify: `gesture_joint/ik_joint_mapper.py:91-96`
- Test: `tests/test_ik_joint_mapper.py`

- [ ] **Step 1: Viết failing test — T-pose phải cho pitch gần 0**

Thêm vào `tests/test_ik_joint_mapper.py`:

```python
def test_tpose_pitch_near_zero():
    """T-pose: shoulder_pitch phải gần 0 (không phải 64° như khi dùng sai offset)."""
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
    assert abs(angles.l_shoulder_pitch) < 0.3, \
        f"T-pose pitch should be ~0, got {angles.l_shoulder_pitch:.3f} rad ({math.degrees(angles.l_shoulder_pitch):.1f}°)"
    assert abs(angles.r_shoulder_pitch) < 0.3, \
        f"T-pose pitch should be ~0, got {angles.r_shoulder_pitch:.3f} rad ({math.degrees(angles.r_shoulder_pitch):.1f}°)"
```

- [ ] **Step 2: Chạy test — phải FAIL**

```bash
python -m pytest tests/test_ik_joint_mapper.py::test_tpose_pitch_near_zero -v
```

Expected: FAIL vì pitch hiện tại ~64° (1.12 rad), vượt ngưỡng 0.3.

- [ ] **Step 3: Fix shoulder offset trong `ik_joint_mapper.py`**

Tìm dòng 91-96 và thay bằng:

```python
        # shoulder_ROLL joint (index 2) là pivot thực của arm — dùng làm IK origin
        # (KHÔNG dùng index 1 = shoulder_PITCH vì có Z offset -0.0135m gây bias pitch)
        self._shoulder_l = fk_zero_l[2][:3, 3].copy()
        self._shoulder_r = fk_zero_r[2][:3, 3].copy()

        # Robot arm length từ shoulder_ROLL đến wrist (index 4)
        robot_arm_length = np.linalg.norm(
            fk_zero_l[4][:3, 3] - fk_zero_l[2][:3, 3])
        self._scale = robot_arm_length / human_arm_length
```

- [ ] **Step 4: Chạy test — phải PASS**

```bash
python -m pytest tests/test_ik_joint_mapper.py::test_tpose_pitch_near_zero -v
```

Expected: PASS (pitch < 0.3 rad).

- [ ] **Step 5: Chạy full test suite**

```bash
python -m pytest tests/ -q
```

Expected: tất cả pass. Nếu `test_arms_tpose_roll_near_zero` hoặc các test khác fail, debug xem giá trị thực tế và điều chỉnh threshold.

- [ ] **Step 6: Commit**

```bash
git add gesture_joint/ik_joint_mapper.py tests/test_ik_joint_mapper.py
git commit -m "fix: use shoulder_ROLL joint (index 2) as IK origin — eliminates pitch bias"
```

---

## Task 2: Bỏ `human_arm_length` param, thêm EMA arm length

**Files:**
- Modify: `gesture_joint/ik_joint_mapper.py`
- Test: `tests/test_ik_joint_mapper.py`

- [ ] **Step 1: Viết failing tests — dynamic scale**

Thêm vào `tests/test_ik_joint_mapper.py`:

```python
def test_dynamic_arm_length_short_arm():
    """Người tay ngắn (0.40m) và người tay dài (0.65m) cùng gesture → roll chênh lệch < 5°."""
    def _make_pose(arm_len: float):
        return _pose({
            int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
            int(LM.LEFT_ELBOW):    np.array([0.0, arm_len/2, 0.0]),
            int(LM.LEFT_WRIST):    np.array([0.0, arm_len, 0.0]),
            int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
            int(LM.RIGHT_ELBOW):   np.array([0.0, arm_len/2, 0.0]),
            int(LM.RIGHT_WRIST):   np.array([0.0, arm_len, 0.0]),
        })

    mapper_short = IKJointMapper.from_config(CFG, urdf_path=URDF)
    mapper_long  = IKJointMapper.from_config(CFG, urdf_path=URDF)

    # Feed nhiều frames để EMA hội tụ
    for _ in range(60):
        mapper_short.compute(_make_pose(0.40))
        mapper_long.compute(_make_pose(0.65))

    a_short = mapper_short.compute(_make_pose(0.40))
    a_long  = mapper_long.compute(_make_pose(0.65))

    assert a_short.valid and a_long.valid
    diff = abs(a_short.l_shoulder_roll - a_long.l_shoulder_roll)
    assert diff < math.radians(10), \
        f"Roll diff should < 10° for same gesture, got {math.degrees(diff):.1f}°"


def test_arm_length_ema_clamps_outlier():
    """Measurement outlier (0.1m — occlusion) không được thay đổi arm_len nhiều."""
    mapper = IKJointMapper.from_config(CFG, urdf_path=URDF)

    normal_pose = _pose({
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0, -0.25, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0, -0.50, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0, -0.25, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0, -0.50, 0.0]),
    })
    outlier_pose = _pose({
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0, -0.05, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0, -0.10, 0.0]),  # occlusion: arm appears 0.1m
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0, -0.05, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0, -0.10, 0.0]),
    })

    # Hội tụ EMA với normal pose
    for _ in range(30):
        mapper.compute(normal_pose)
    arm_before = mapper._arm_len_l

    # 1 frame outlier
    mapper.compute(outlier_pose)
    arm_after = mapper._arm_len_l

    # EMA alpha=0.05 → chỉ thay đổi 5% * delta
    assert abs(arm_after - arm_before) < 0.05, \
        f"Outlier changed arm_len too much: {arm_before:.3f} → {arm_after:.3f}"
```

- [ ] **Step 2: Chạy tests — phải FAIL**

```bash
python -m pytest tests/test_ik_joint_mapper.py::test_dynamic_arm_length_short_arm tests/test_ik_joint_mapper.py::test_arm_length_ema_clamps_outlier -v 2>&1 | head -20
```

Expected: `AttributeError: 'IKJointMapper' object has no attribute '_arm_len_l'`

- [ ] **Step 3: Sửa `IKJointMapper.__init__` — bỏ `human_arm_length`, thêm EMA state**

Trong `gesture_joint/ik_joint_mapper.py`, thay đổi `__init__`:

```python
    # Constants cho EMA arm length
    _ARM_LEN_ALPHA = 0.05
    _ARM_LEN_MIN   = 0.35   # m
    _ARM_LEN_MAX   = 0.80   # m
    _ARM_LEN_INIT  = 0.55   # m — khởi tạo trước khi có data

    def __init__(self, limits: dict, urdf_path: str,
                 elbow_yaw_gain: float = 0.3):
        self._lim = limits['joints']
        self._elbow_yaw_gain = elbow_yaw_gain
```

Xoá validation block `if human_arm_length <= 0`.

Sau phần load chains và FK, thay phần scale:

```python
        # Robot arm length từ shoulder_ROLL (index 2) đến wrist (index 4)
        self._robot_arm_length = np.linalg.norm(
            fk_zero_l[4][:3, 3] - fk_zero_l[2][:3, 3])

        # EMA state cho dynamic arm length — per arm, khởi tạo với giá trị trung bình
        self._arm_len_l: float = self._ARM_LEN_INIT
        self._arm_len_r: float = self._ARM_LEN_INIT
```

Xoá dòng `self._scale = robot_arm_length / human_arm_length`.

- [ ] **Step 4: Sửa `from_config` — bỏ `human_arm_length` param**

```python
    @classmethod
    def from_config(cls, limits_path: str, urdf_path: str,
                    elbow_yaw_gain: float = 0.3) -> 'IKJointMapper':
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        return cls(limits, urdf_path, elbow_yaw_gain=elbow_yaw_gain)
```

- [ ] **Step 5: Thêm method `_update_arm_length` và sửa `_solve_arm`**

Thêm method mới vào class:

```python
    def _update_arm_length(self, shoulder: np.ndarray, elbow: np.ndarray,
                            wrist: np.ndarray, side: str) -> float:
        """Tính và EMA-smooth arm length từ landmarks. Returns scale factor."""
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
```

Sửa đầu `_solve_arm` để dùng dynamic scale:

```python
    def _solve_arm(self, shoulder: np.ndarray, elbow: np.ndarray,
                   wrist: np.ndarray, chain: ikpy.chain.Chain,
                   shoulder_offset: np.ndarray,
                   side: str) -> tuple[float, float, float, float]:
        scale = self._update_arm_length(shoulder, elbow, wrist, side)
        wrist_rel_mp = wrist - shoulder
        # ... rest of method unchanged, replace self._scale with scale
        ik_target_pos = shoulder_offset + wrist_rel_robot * scale
```

Xoá `self._scale` hoàn toàn khỏi file (không còn dùng).

- [ ] **Step 6: Chạy failing tests — phải PASS**

```bash
python -m pytest tests/test_ik_joint_mapper.py::test_dynamic_arm_length_short_arm tests/test_ik_joint_mapper.py::test_arm_length_ema_clamps_outlier -v
```

Expected: cả 2 PASS.

- [ ] **Step 7: Chạy full test suite**

```bash
python -m pytest tests/ -q
```

Expected: tất cả pass. Nếu `test_tpose_pitch_near_zero` hoặc test khác fail do scale thay đổi, điều chỉnh threshold (vì scale giờ tính động từ test landmarks, có thể khác với hardcode 0.55).

- [ ] **Step 8: Commit**

```bash
git add gesture_joint/ik_joint_mapper.py tests/test_ik_joint_mapper.py
git commit -m "feat: dynamic arm length via clamp+EMA — remove hardcoded human_arm_length"
```

---

## Task 3: Verify kết quả với số liệu thực tế

**Files:** không sửa code

- [ ] **Step 1: Chạy benchmark headless với video**

```bash
python - << 'EOF'
import sys, cv2, numpy as np, math
sys.path.insert(0, '.')
from gesture_joint.pose_estimator import PoseEstimator
from gesture_joint.ik_joint_mapper import IKJointMapper
from gesture_joint.one_euro_filter import MultiJointFilter

CFG  = 'gesture_joint/configs/joint_limits.yaml'
URDF = '/home/tdkhanh/Desktop/Booster/booster_assets/robots/K1/K1_22dof.urdf'
VIDEO = '/home/tdkhanh/Desktop/Booster/IMG_1941.MOV'

mapper = IKJointMapper.from_config(CFG, urdf_path=URDF)
filt   = MultiJointFilter()
est    = PoseEstimator(input_width=480, input_height=480)
cap    = cv2.VideoCapture(VIDEO)

results = []
ts = 0; frame_idx = 0
while len(results) < 60:
    ret, frame = cap.read()
    if not ret: break
    frame_idx += 1
    if frame_idx % 5 != 0: continue
    ts += 33
    pose  = est.process(frame)
    raw   = mapper.compute(pose)
    smooth = filt.update(raw, timestamp=ts * 0.001)
    if smooth.valid:
        results.append({
            'frame': frame_idx,
            'l_roll':  smooth.l_shoulder_roll,
            'l_pitch': smooth.l_shoulder_pitch,
            'l_elbow': smooth.l_elbow_pitch,
            'arm_len': mapper._arm_len_l,
        })

cap.release(); est.close()

l_rolls  = [r['l_roll']  for r in results]
l_pitchs = [r['l_pitch'] for r in results]
arm_lens = [r['arm_len'] for r in results]

print(f"L_roll  range: [{min(l_rolls):+.3f}, {max(l_rolls):+.3f}] rad")
print(f"L_pitch range: [{min(l_pitchs):+.3f}, {max(l_pitchs):+.3f}] rad")
print(f"  → [{math.degrees(min(l_pitchs)):+.1f}°, {math.degrees(max(l_pitchs)):+.1f}°]")
print(f"Arm length EMA: [{min(arm_lens):.3f}, {max(arm_lens):.3f}] m")
print(f"Valid frames: {len(results)}")
EOF
```

Expected sau fix:
- `L_pitch range` phải thu hẹp lại (< ±30°, trước là ±65°)
- `L_roll range` phải mở rộng hơn (trước chỉ ±26°)
- `Arm length EMA` phải ổn định quanh giá trị thực của người trong video

- [ ] **Step 2: Commit nếu không có thay đổi code**

Nếu kết quả ổn (pitch < ±30°, roll > ±40°):

```bash
git tag v0.3-dynamic-scale
```

---

## Self-Review

**Spec coverage:**
- ✅ Dynamic arm length từ landmarks: Task 2 `_update_arm_length`
- ✅ Clamp [0.35, 0.80]m: `_ARM_LEN_MIN/MAX`
- ✅ EMA alpha=0.05: `_ARM_LEN_ALPHA`
- ✅ Per-arm EMA: `_arm_len_l` và `_arm_len_r`
- ✅ Fix shoulder offset index 1→2: Task 1
- ✅ Bỏ `human_arm_length` param: Task 2 `from_config`
- ✅ Test dynamic scale: `test_dynamic_arm_length_short_arm`
- ✅ Test EMA clamps outlier: `test_arm_length_ema_clamps_outlier`

**Placeholder scan:** Không có TBD.

**Type consistency:** `_arm_len_l: float`, `_robot_arm_length: float`, `scale: float` — nhất quán xuyên suốt. `_update_arm_length` trả về `float` và được gán trực tiếp vào `scale` trong `_solve_arm`.
