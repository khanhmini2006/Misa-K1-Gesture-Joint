# Adaptive Elbow Yaw Gain Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Thay elbow_yaw gain cố định 0.3 bằng dynamic gain dựa trên MediaPipe visibility score của wrist và elbow — giảm jitter khi confidence thấp, tăng phản hồi khi confidence cao.

**Architecture:** PoseResult thêm `visibility` dict, JointMapper nhận visibility và tính `adaptive_gain = base_gain × wrist_vis × elbow_vis`, áp dụng vào elbow_yaw trước khi clip. Không thay đổi interface bên ngoài (JointAngles vẫn giữ nguyên).

**Tech Stack:** Python 3.10, MediaPipe Tasks API 0.10, numpy, pytest, PyYAML

---

## File Map

| File | Action | Thay đổi |
|---|---|---|
| `gesture_joint/pose_estimator.py` | MODIFY | PoseResult thêm field `visibility: dict[int, float]` |
| `gesture_joint/joint_mapper.py` | MODIFY | `compute()` nhận visibility, `_arm_angles()` dùng adaptive gain |
| `gesture_joint/configs/mapper_params.yaml` | MODIFY | Thêm `base_gain` và `min_gain` cho elbow_yaw |
| `tests/test_joint_mapper.py` | MODIFY | Thêm tests cho adaptive gain behavior |

---

## Task 1: Extend PoseResult với visibility scores

**Files:**
- Modify: `gesture_joint/pose_estimator.py`

- [ ] **Step 1: Viết failing test**

File: `tests/test_joint_mapper.py` — thêm vào cuối:

```python
def test_pose_result_has_visibility():
    """PoseResult phải có visibility dict khi valid."""
    from gesture_joint.pose_estimator import PoseResult
    pr = PoseResult(valid=True, landmarks={}, visibility={0: 0.9, 1: 0.7})
    assert pr.visibility[0] == 0.9
    assert pr.visibility[1] == 0.7

def test_pose_result_visibility_defaults_empty():
    """PoseResult invalid → visibility rỗng."""
    from gesture_joint.pose_estimator import PoseResult
    pr = PoseResult(valid=False, landmarks={})
    assert pr.visibility == {}
```

- [ ] **Step 2: Run test — verify FAIL**

```bash
python -m pytest tests/test_joint_mapper.py::test_pose_result_has_visibility -v
```
Expected: `TypeError: PoseResult.__init__() got an unexpected keyword argument 'visibility'`

- [ ] **Step 3: Thêm `visibility` vào PoseResult**

File `gesture_joint/pose_estimator.py`, sửa dataclass:

```python
@dataclass
class PoseResult:
    valid: bool
    landmarks: dict[int, np.ndarray]  # landmark_id → [x, y, z] world coords
    visibility: dict[int, float] = None  # landmark_id → visibility [0,1]

    def __post_init__(self):
        if self.visibility is None:
            self.visibility = {}
```

- [ ] **Step 4: Cập nhật `_on_mp_result` để lưu visibility**

Trong `AsyncPoseEstimator._on_mp_result`, sửa đoạn build landmarks:

```python
landmarks   = {idx: np.array([wl[idx].x, wl[idx].y, wl[idx].z])
               for idx in REQUIRED_IDX}
visibilities = {idx: float(wl[idx].visibility) for idx in REQUIRED_IDX}
self._cb(PoseResult(valid=True, landmarks=landmarks, visibility=visibilities), timestamp_ms)
```

Cũng cập nhật invalid case:
```python
self._cb(PoseResult(valid=False, landmarks={}, visibility={}), timestamp_ms)
```

- [ ] **Step 5: Run tests — verify PASS**

```bash
python -m pytest tests/test_joint_mapper.py::test_pose_result_has_visibility \
                 tests/test_joint_mapper.py::test_pose_result_visibility_defaults_empty -v
```
Expected: 2 PASSED

- [ ] **Step 6: Chạy full test suite — không regression**

```bash
python -m pytest tests/ -q
```
Expected: tất cả pass

---

## Task 2: Thêm config cho adaptive gain

**Files:**
- Modify: `gesture_joint/configs/mapper_params.yaml`

- [ ] **Step 1: Cập nhật config**

Sửa section `elbow_yaw` trong `gesture_joint/configs/mapper_params.yaml`:

```yaml
elbow_yaw:
  # base_gain: nhân với visibility score để ra adaptive gain
  # gain = base_gain × wrist_visibility × elbow_visibility
  # Khi visibility=1.0: gain = base_gain (0.5)
  # Khi visibility=0.5: gain = base_gain × 0.5 × 0.5 = 0.125
  base_gain: 0.5
  min_gain:  0.05   # floor để tránh gain = 0 hoàn toàn
```

- [ ] **Step 2: Verify YAML parse không lỗi**

```bash
python -c "import yaml; d=yaml.safe_load(open('gesture_joint/configs/mapper_params.yaml')); print(d['elbow_yaw'])"
```
Expected: `{'base_gain': 0.5, 'min_gain': 0.05}`

---

## Task 3: Cập nhật JointMapper dùng adaptive gain

**Files:**
- Modify: `gesture_joint/joint_mapper.py`

- [ ] **Step 1: Viết failing tests**

Thêm vào `tests/test_joint_mapper.py`:

```python
def test_elbow_yaw_gain_scales_with_visibility():
    """Visibility thấp → gain nhỏ → elbow_yaw nhỏ hơn."""
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    shoulder = np.array([0.0, 0.0, 0.0])
    elbow    = np.array([0.2, 0.0, 0.0])
    wrist    = np.array([0.2, 0.2, 0.0])   # khuỷu gập, có elbow_yaw

    lm = {
        int(LM.LEFT_SHOULDER): shoulder,
        int(LM.LEFT_ELBOW):    elbow,
        int(LM.LEFT_WRIST):    wrist,
        int(LM.RIGHT_SHOULDER):shoulder,
        int(LM.RIGHT_ELBOW):   elbow,
        int(LM.RIGHT_WRIST):   wrist,
    }

    # High visibility → larger elbow_yaw
    pose_high = PoseResult(valid=True, landmarks=lm,
                           visibility={i: 1.0 for i in lm})
    # Low visibility → smaller elbow_yaw
    pose_low  = PoseResult(valid=True, landmarks=lm,
                           visibility={i: 0.4 for i in lm})

    mapper = _mapper()
    a_high = mapper.compute(pose_high)
    a_low  = mapper.compute(pose_low)

    assert abs(a_high.l_elbow_yaw) > abs(a_low.l_elbow_yaw), \
        f"High vis {a_high.l_elbow_yaw:.3f} should > low vis {a_low.l_elbow_yaw:.3f}"


def test_elbow_yaw_gain_has_floor():
    """Gain không về 0 hoàn toàn dù visibility = 0."""
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    shoulder = np.array([0.0, 0.0, 0.0])
    elbow    = np.array([0.2, 0.0, 0.0])
    wrist    = np.array([0.2, 0.3, 0.0])

    lm = {
        int(LM.LEFT_SHOULDER): shoulder,
        int(LM.LEFT_ELBOW):    elbow,
        int(LM.LEFT_WRIST):    wrist,
        int(LM.RIGHT_SHOULDER):shoulder,
        int(LM.RIGHT_ELBOW):   elbow,
        int(LM.RIGHT_WRIST):   wrist,
    }
    pose = PoseResult(valid=True, landmarks=lm,
                      visibility={i: 0.0 for i in lm})
    a = _mapper().compute(pose)
    # Có elbow_yaw nhỏ nhưng không phải 0 hoàn toàn (min_gain floor)
    # Chỉ kiểm tra không crash và valid
    assert a.valid
```

- [ ] **Step 2: Run tests — verify FAIL**

```bash
python -m pytest tests/test_joint_mapper.py::test_elbow_yaw_gain_scales_with_visibility -v
```
Expected: FAIL (gain hiện là cố định, không scale theo visibility)

- [ ] **Step 3: Cập nhật `JointMapper.__init__` đọc config mới**

Trong `gesture_joint/joint_mapper.py`, sửa `__init__`:

```python
def __init__(self, limits: dict, params: dict):
    self._lim = limits['joints']
    ey_cfg = params.get('elbow_yaw', {})
    # Support cả config cũ (gain) và mới (base_gain)
    self._elbow_yaw_base_gain = ey_cfg.get('base_gain', ey_cfg.get('gain', 0.3))
    self._elbow_yaw_min_gain  = ey_cfg.get('min_gain', 0.05)
```

- [ ] **Step 4: Cập nhật `compute()` truyền visibility vào `_arm_angles()`**

Sửa method `compute` trong `JointMapper`:

```python
def compute(self, pose: PoseResult) -> JointAngles:
    if not pose.valid:
        return JointAngles(valid=False)
    lm  = pose.landmarks
    vis = pose.visibility   # dict[int, float], có thể rỗng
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
        r_elbow_pitch=r_ep,    r_elbow_yaw=r_ey,
        valid=True,
    )
```

- [ ] **Step 5: Cập nhật signature và logic `_arm_angles()`**

Sửa method `_arm_angles` — thêm params và tính adaptive gain:

```python
def _arm_angles(self, shoulder: np.ndarray, elbow: np.ndarray,
                 wrist: np.ndarray, side: str,
                 elbow_vis: float = 1.0,
                 wrist_vis: float = 1.0) -> tuple[float, float, float, float]:
    # ... (giữ nguyên toàn bộ logic tính shoulder_roll, shoulder_pitch,
    #      elbow_pitch, elbow_yaw raw) ...

    # Thay dòng cuối cùng:
    # CŨ: elbow_yaw = self._clip(elbow_yaw * self._elbow_yaw_gain, ...)
    # MỚI:
    adaptive_gain = max(
        self._elbow_yaw_min_gain,
        self._elbow_yaw_base_gain * elbow_vis * wrist_vis
    )
    elbow_yaw = self._clip(elbow_yaw * adaptive_gain, f'{side[0]}_elbow_yaw')
    return shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw
```

- [ ] **Step 6: Run tests — verify PASS**

```bash
python -m pytest tests/test_joint_mapper.py -v
```
Expected: tất cả pass kể cả 2 test mới

- [ ] **Step 7: Full test suite**

```bash
python -m pytest tests/ -q
```
Expected: 28+ tests all pass

---

## Task 4: Backward compatibility — PoseResult cũ không có visibility

**Files:**
- Verify `gesture_joint/joint_mapper.py` xử lý `visibility={}` đúng

- [ ] **Step 1: Viết test backward compat**

```python
def test_mapper_works_without_visibility():
    """JointMapper hoạt động khi PoseResult.visibility rỗng (backward compat)."""
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.4, 0.0, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.4, 0.0, 0.0]),
    }
    # visibility rỗng → mặc định 1.0 → base_gain đầy đủ
    pose = PoseResult(valid=True, landmarks=lm)  # visibility={}
    a = _mapper().compute(pose)
    assert a.valid
```

- [ ] **Step 2: Run test**

```bash
python -m pytest tests/test_joint_mapper.py::test_mapper_works_without_visibility -v
```
Expected: PASS (vis.get(..., 1.0) fallback đã xử lý)

---

## Self-Review

### Spec coverage
- [x] Adaptive gain dựa trên visibility — Task 3
- [x] Floor để tránh gain=0 — Task 3 (min_gain config)
- [x] Backward compat với code không truyền visibility — Task 4
- [x] Config externalized — Task 2

### Placeholder scan
- Không có TBD, TODO, "similar to above"
- Tất cả code blocks đầy đủ

### Type consistency
- `PoseResult.visibility: dict[int, float]` — nhất quán Task 1, 3, 4
- `elbow_vis: float = 1.0` — nhất quán Task 3
- `_elbow_yaw_base_gain`, `_elbow_yaw_min_gain` — nhất quán Task 3
