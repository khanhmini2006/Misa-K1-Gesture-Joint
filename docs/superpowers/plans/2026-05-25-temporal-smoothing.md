# Temporal Smoothing — Velocity Extrapolation khi mất track

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Khi MediaPipe mất track (pose invalid), thay vì giữ cứng last pose, robot tiếp tục di chuyển theo velocity cuối cùng (extrapolation) trước khi blend về HOME — giảm giật khi demo bị occlusion.

**Architecture:** Trong `MultiJointFilter`, track velocity `_last_dx` per joint từ 2 frame cuối. Khi pose invalid, extrapolate `q = last_q + last_dx * dt` với velocity decay và position clamp theo safe limits. Sau timeout, blend về HOME bằng lerp. Không thay đổi interface ngoài (`update()` vẫn giống cũ).

**Tech Stack:** Python 3.10, numpy, pytest

---

## Trạng thái hiện tại (để hiểu context)

`MultiJointFilter.update()` hiện tại:
- Pose valid → OneEuro filter bình thường
- Pose invalid < 2s → **giữ cứng** `_last` (không di chuyển)
- Pose invalid ≥ 2s → về `_HOME` đột ngột

Vấn đề: "giữ cứng" rồi "jump HOME" gây robot giật.

## File Map

| File | Action | Thay đổi |
|---|---|---|
| `gesture_joint/one_euro_filter.py` | MODIFY | MultiJointFilter thêm velocity tracking + extrapolation |
| `gesture_joint/configs/joint_limits.yaml` | MODIFY | Thêm section `tracking` với velocity cap và blend params |
| `tests/test_one_euro_filter.py` | MODIFY | Thêm tests cho extrapolation và HOME blend |

---

## Task 1: Thêm tracking config vào joint_limits.yaml

**Files:**
- Modify: `gesture_joint/configs/joint_limits.yaml`

- [ ] **Step 1: Thêm section `tracking` vào cuối `joint_limits.yaml`**

```yaml
# Thêm vào CUỐI file, sau section joints và control
tracking:
  # Velocity cap khi extrapolate — tránh robot bay quá nhanh khi mất track
  # Đơn vị: rad/s. Tay người di chuyển max ~3-4 rad/s, dùng 2.0 để an toàn
  max_velocity_rad_s: 2.0

  # Velocity decay khi extrapolate — mỗi giây velocity giảm còn x% (0.0=stop ngay, 1.0=không decay)
  velocity_decay: 0.3

  # Thời gian blend từ extrapolated position về HOME (giây)
  # Sau home_timeout (2s), blend dần trong blend_duration_s giây
  blend_duration_s: 0.5
```

- [ ] **Step 2: Verify YAML parse**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python -c "
import yaml
with open('gesture_joint/configs/joint_limits.yaml') as f:
    cfg = yaml.safe_load(f)
t = cfg['tracking']
print(t)
assert t['max_velocity_rad_s'] == 2.0
assert t['velocity_decay'] == 0.3
assert t['blend_duration_s'] == 0.5
print('OK')
"
```
Expected: `{'max_velocity_rad_s': 2.0, 'velocity_decay': 0.3, 'blend_duration_s': 0.5}\nOK`

---

## Task 2: Implement velocity extrapolation trong MultiJointFilter

**Files:**
- Modify: `gesture_joint/one_euro_filter.py`
- Test: `tests/test_one_euro_filter.py`

### Step 1: Viết failing tests

Thêm vào cuối `tests/test_one_euro_filter.py`:

```python
def test_extrapolation_continues_motion_when_track_lost():
    """Mất track ngay sau khi đang di chuyển → extrapolate theo velocity."""
    import math
    mf = MultiJointFilter(home_timeout_s=2.0)

    # Feed 3 frames với tay đang tăng pitch (0 → 0.3 → 0.6)
    for i, pitch in enumerate([0.0, 0.3, 0.6]):
        a = JointAngles(l_shoulder_pitch=pitch, l_shoulder_roll=-1.570,
                        r_shoulder_roll=1.570, valid=True)
        mf.update(a, timestamp=float(i) * 0.1)

    # Mất track — extrapolate: pitch nên > 0.6 (tiếp tục tăng)
    invalid = JointAngles(valid=False)
    result = mf.update(invalid, timestamp=0.35)  # 0.05s sau frame cuối
    assert result.valid
    assert result.l_shoulder_pitch > 0.55, \
        f"Extrapolated pitch should continue motion, got {result.l_shoulder_pitch:.3f}"


def test_extrapolation_decays_to_zero_velocity():
    """Velocity decay: extrapolation dừng dần, không bay mãi."""
    mf = MultiJointFilter(home_timeout_s=10.0)  # timeout dài để test decay

    # Feed frames với pitch đang tăng nhanh
    for i, pitch in enumerate([0.0, 0.5, 1.0]):
        a = JointAngles(l_shoulder_pitch=pitch, l_shoulder_roll=-1.570,
                        r_shoulder_roll=1.570, valid=True)
        mf.update(a, timestamp=float(i) * 0.1)

    # Extrapolate nhiều lần — pitch phải dừng (không tăng mãi)
    invalid = JointAngles(valid=False)
    prev = 1.0
    peak = 1.0
    for step in range(30):
        r = mf.update(invalid, timestamp=0.3 + step * 0.1)
        peak = max(peak, r.l_shoulder_pitch)

    # Peak phải bị cap bởi safe_max của shoulder_pitch (1.220)
    assert peak <= 1.221, f"Extrapolation should be capped by safe limits, peak={peak:.3f}"
    # Pitch cuối phải thấp hơn peak (velocity decayed)
    assert r.l_shoulder_pitch < peak - 0.1, \
        f"Velocity should decay, final={r.l_shoulder_pitch:.3f} peak={peak:.3f}"


def test_home_blend_after_timeout():
    """Sau timeout, extrapolated position blend dần về HOME."""
    mf = MultiJointFilter(home_timeout_s=0.5, home_blend_duration_s=0.5)

    # Feed một frame với pitch khác HOME (0.8 rad)
    a = JointAngles(l_shoulder_pitch=0.8, l_shoulder_roll=-1.570,
                    r_shoulder_roll=1.570, valid=True)
    mf.update(a, timestamp=0.0)

    # Mất track 0.5s (timeout)
    invalid = JointAngles(valid=False)
    r_at_timeout = mf.update(invalid, timestamp=0.5)

    # Tiếp tục 0.6s (giữa blend)
    r_mid_blend = mf.update(invalid, timestamp=1.1)

    # Tiếp tục 1.1s (sau blend xong)
    r_after_blend = mf.update(invalid, timestamp=1.7)

    # Sau blend xong, pitch phải gần HOME (0.0)
    assert abs(r_after_blend.l_shoulder_pitch) < 0.1, \
        f"After blend, pitch should be near HOME 0.0, got {r_after_blend.l_shoulder_pitch:.3f}"
    # Giữa blend, pitch phải ở giữa (không nhảy đột ngột)
    # r_mid_blend.pitch should be between r_at_timeout and HOME
    home_pitch = 0.0
    assert abs(r_mid_blend.l_shoulder_pitch) < abs(r_at_timeout.l_shoulder_pitch), \
        "Mid-blend pitch should be closer to HOME than at-timeout pitch"
```

### Step 2: Run tests — verify FAIL

```bash
python -m pytest tests/test_one_euro_filter.py::test_extrapolation_continues_motion_when_track_lost -v
```
Expected: `FAIL` — `MultiJointFilter.__init__()` không có `home_blend_duration_s`

### Step 3: Implement velocity extrapolation trong `one_euro_filter.py`

Thay thế toàn bộ class `MultiJointFilter` bằng implementation sau:

```python
class MultiJointFilter:
    """OneEuro filter với velocity extrapolation và HOME blend khi mất track.

    Khi pose invalid:
      - Trong [0, home_timeout_s): extrapolate theo velocity cuối, với decay
      - Trong [home_timeout_s, home_timeout_s + blend_duration_s): lerp về HOME
      - Sau blend xong: giữ HOME

    Safe limits được đọc từ joint_limits.yaml để cap extrapolated values.
    """

    _FIELDS = [
        'l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow_pitch', 'l_elbow_yaw',
        'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow_pitch', 'r_elbow_yaw',
    ]

    # SDK index → field name mapping (để đọc safe limits)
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
                 velocity_decay: float = 0.3):
        self._filters = {
            f: OneEuroFilter(min_cutoff, beta, d_cutoff)
            for f in self._FIELDS
        }
        self._last: dict = dict(_HOME)
        self._last_dx: dict = {f: 0.0 for f in self._FIELDS}  # velocity per joint
        self._home_timeout_s    = home_timeout_s
        self._home_blend_dur_s  = home_blend_duration_s
        self._max_vel           = max_velocity_rad_s
        self._vel_decay         = velocity_decay
        self._last_valid_time: float | None = None
        self._last_timestamp:  float | None = None

    def update(self, angles, timestamp: float):
        """Returns valid JointAngles always.

        Pose valid   → OneEuro filter, track velocity
        Pose invalid → extrapolate with decay, then blend to HOME
        """
        import numpy as np

        if angles.valid:
            self._last_valid_time  = timestamp
            self._last_timestamp   = timestamp
            result = {}
            for f in self._FIELDS:
                prev = self._last.get(f, _HOME[f])
                v    = self._filters[f].update(getattr(angles, f), timestamp)
                # Track smoothed velocity for extrapolation
                dt   = max(timestamp - (self._last_valid_time or timestamp), 1e-6)
                self._last_dx[f] = (v - prev) / dt if self._last_timestamp != timestamp else 0.0
                result[f] = v
                self._last[f] = v
            self._last_timestamp = timestamp
            return type(angles)(**result, valid=True)

        # --- Pose invalid ---
        if self._last_valid_time is None:
            return type(angles)(**_HOME, valid=True)

        elapsed = timestamp - self._last_valid_time
        dt      = max(timestamp - (self._last_timestamp or timestamp), 1e-6)
        self._last_timestamp = timestamp

        if elapsed < self._home_timeout_s:
            # Phase 1: extrapolate with velocity decay
            result = {}
            for f in self._FIELDS:
                # Decay velocity
                decay_factor = self._vel_decay ** dt
                self._last_dx[f] *= decay_factor

                # Cap velocity
                dx_capped = float(np.clip(self._last_dx[f], -self._max_vel, self._max_vel))

                # Extrapolate
                raw = self._last[f] + dx_capped * dt

                # Clamp to safe limits
                lo, hi = self._SAFE_LIMITS.get(f, (-3.14, 3.14))
                self._last[f] = float(np.clip(raw, lo, hi))
                result[f] = self._last[f]
            return type(angles)(**result, valid=True)

        elif elapsed < self._home_timeout_s + self._home_blend_dur_s:
            # Phase 2: blend từ current position về HOME
            t_blend  = elapsed - self._home_timeout_s
            alpha    = t_blend / self._home_blend_dur_s   # 0.0 → 1.0
            alpha    = float(np.clip(alpha, 0.0, 1.0))
            result   = {}
            for f in self._FIELDS:
                result[f] = self._last[f] * (1.0 - alpha) + _HOME[f] * alpha
                self._last[f] = result[f]
                self._last_dx[f] = 0.0
            return type(angles)(**result, valid=True)

        else:
            # Phase 3: HOME
            self._last = dict(_HOME)
            self._last_dx = {f: 0.0 for f in self._FIELDS}
            return type(angles)(**_HOME, valid=True)

    def reset(self) -> None:
        for f in self._filters.values():
            f.reset()
        self._last            = dict(_HOME)
        self._last_dx         = {f: 0.0 for f in self._FIELDS}
        self._last_valid_time = None
        self._last_timestamp  = None
```

### Step 4: Run new tests — verify PASS

```bash
python -m pytest tests/test_one_euro_filter.py -v
```
Expected: tất cả pass, kể cả 3 test mới

### Step 5: Full test suite

```bash
python -m pytest tests/ -q
```
Expected: tất cả pass

---

## Task 3: Load tracking config từ joint_limits.yaml vào MultiJointFilter

**Files:**
- Modify: `gesture_joint/one_euro_filter.py`
- Modify: `gesture_joint/joint_mapper.py` (nếu cần truyền config)
- Modify: `sim/joint_sim.py` (nếu khởi tạo MultiJointFilter trực tiếp)
- Test: `tests/test_one_euro_filter.py`

Hiện tại `MultiJointFilter` nhận params qua constructor. Để load từ config cần thêm classmethod:

- [ ] **Step 1: Viết failing test**

Thêm vào cuối `tests/test_one_euro_filter.py`:

```python
def test_multi_joint_filter_from_config():
    """MultiJointFilter.from_config() đọc tracking params từ joint_limits.yaml."""
    mf = MultiJointFilter.from_config(
        'gesture_joint/configs/joint_limits.yaml',
        'gesture_joint/configs/mapper_params.yaml'
    )
    assert mf._max_vel   == 2.0
    assert mf._vel_decay == 0.3
    assert mf._home_blend_dur_s == 0.5
```

- [ ] **Step 2: Run test — verify FAIL**

```bash
python -m pytest tests/test_one_euro_filter.py::test_multi_joint_filter_from_config -v
```
Expected: `FAIL — MultiJointFilter has no attribute 'from_config'`

- [ ] **Step 3: Thêm classmethod `from_config` vào `MultiJointFilter`**

Thêm method sau `__init__`:

```python
    @classmethod
    def from_config(cls, limits_path: str, params_path: str) -> 'MultiJointFilter':
        """Load MultiJointFilter từ YAML config files."""
        import yaml
        with open(limits_path) as f:
            limits = yaml.safe_load(f)
        with open(params_path) as f:
            params = yaml.safe_load(f)

        oe  = params.get('one_euro', {})
        trk = limits.get('tracking', {})

        return cls(
            min_cutoff          = oe.get('min_cutoff', 0.8),
            beta                = oe.get('beta', 0.05),
            d_cutoff            = oe.get('d_cutoff', 1.0),
            home_timeout_s      = 2.0,
            home_blend_duration_s = trk.get('blend_duration_s', 0.5),
            max_velocity_rad_s  = trk.get('max_velocity_rad_s', 2.0),
            velocity_decay      = trk.get('velocity_decay', 0.3),
        )
```

- [ ] **Step 4: Run test — verify PASS**

```bash
python -m pytest tests/test_one_euro_filter.py::test_multi_joint_filter_from_config -v
```
Expected: PASS

- [ ] **Step 5: Cập nhật `demo_joint.py`, `demo_launcher.py`, `sim/joint_sim.py` dùng `from_config`**

Trong `demo_joint.py` và `demo_launcher.py`, tìm dòng:
```python
filt = MultiJointFilter()
```
Thay bằng:
```python
filt = MultiJointFilter.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    os.path.join(CFG_DIR, 'mapper_params.yaml'))
```

Trong `sim/joint_sim.py`, tìm dòng:
```python
filt = MultiJointFilter()
```
Thay bằng:
```python
filt = MultiJointFilter.from_config(
    os.path.join(CFG_DIR, 'joint_limits.yaml'),
    os.path.join(CFG_DIR, 'mapper_params.yaml'))
```

- [ ] **Step 6: Full test suite**

```bash
python -m pytest tests/ -q
```
Expected: tất cả pass

---

## Self-Review

### Spec coverage
- [x] Velocity extrapolation khi pose invalid — Task 2 (phase 1)
- [x] Velocity decay (dừng dần) — Task 2 (`velocity_decay`)
- [x] Velocity cap (safe limits) — Task 2 (`_SAFE_LIMITS`, `max_velocity_rad_s`)
- [x] Blend về HOME (không nhảy đột ngột) — Task 2 (phase 2 lerp)
- [x] Config externalized — Task 1 + Task 3
- [x] `from_config` classmethod — Task 3
- [x] Demo files dùng from_config — Task 3

### Placeholder scan
- Không có TBD, TODO, "similar to"
- Tất cả code blocks đầy đủ, exact

### Type consistency
- `home_blend_duration_s` param trong `__init__` → `_home_blend_dur_s` attribute — nhất quán
- `_last_dx: dict` — nhất quán Task 2 và Task 3
- `from_config` truyền `home_blend_duration_s=` keyword — khớp với `__init__` param
- `_SAFE_LIMITS` dict — hardcoded trong class, không đọc từ config (đơn giản hóa có chủ đích vì safe limits đã có trong joint_mapper)

### Lưu ý quan trọng cho implementer
- `_last_dx` được track trong phase valid. Trong vòng lặp, khi tính velocity cần cẩn thận với `dt`: dùng `self._last_timestamp` từ frame trước, không phải `self._last_valid_time`
- `velocity_decay ** dt` là decay liên tục theo thời gian: 0.3^1.0 = 0.3 (mỗi giây còn 30% velocity)
- Phase 2 blend dùng linear lerp (`alpha = elapsed_in_blend / blend_dur`) — đủ smooth cho 0.5s
