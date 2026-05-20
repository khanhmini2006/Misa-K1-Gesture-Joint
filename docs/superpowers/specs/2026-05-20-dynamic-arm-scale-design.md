# Dynamic Arm Length Scale — Design Spec

**Date:** 2026-05-20
**Status:** Approved

---

## Problem

`IKJointMapper` hiện tại dùng `human_arm_length = 0.55m` hardcode làm denominator cho scale factor:

```python
self._scale = robot_arm_length / human_arm_length
```

Hệ quả:
- Người tay dài 65cm → robot under-reach ~16%
- Người tay ngắn 45cm → robot over-reach ~22%
- Bug liên quan: shoulder offset dùng sai joint (shoulder_PITCH thay vì shoulder_ROLL) → pitch bias ~64°

---

## Solution

### 1. Dynamic arm length — tính từ MediaPipe mỗi frame

Thay vì hardcode, đo trực tiếp từ landmarks:

```
human_arm_length = norm(elbow - shoulder) + norm(wrist - elbow)
```

MediaPipe world landmarks cung cấp tọa độ 3D (mét) — phép tính này trực tiếp và không cần calibration.

### 2. Lọc nhiễu: Percentile clamp + EMA

```python
ARM_LEN_ALPHA = 0.05   # EMA — hội tụ sau ~60 frames (~2s @ 30fps)
ARM_LEN_MIN   = 0.35   # m — floor: arm ngắn nhất (trẻ em, người thấp)
ARM_LEN_MAX   = 0.80   # m — ceil: arm dài nhất
ARM_LEN_INIT  = 0.55   # m — khởi tạo trước khi có measurement
```

Per-frame:
```python
raw     = norm(elbow - shoulder) + norm(wrist - elbow)
clamped = clip(raw, ARM_LEN_MIN, ARM_LEN_MAX)
self._arm_len = ARM_LEN_ALPHA * clamped + (1 - ARM_LEN_ALPHA) * self._arm_len
scale   = robot_arm_length / self._arm_len
```

Mỗi arm (trái/phải) có EMA riêng: `_arm_len_l` và `_arm_len_r`.

### 3. Fix shoulder offset bug

Đổi từ shoulder_PITCH joint làm IK origin sang shoulder_ROLL joint:

```python
# Trước (sai — pitch joint, Z=0.1845):
self._shoulder_l = fk_zero_l[1][:3, 3]

# Sau (đúng — roll joint, Z=0.171):
self._shoulder_l = fk_zero_l[2][:3, 3]
```

Tương tự cho robot_arm_length:
```python
# Trước: norm(wrist - pitch_joint) = 0.234m
robot_arm_length = norm(fk_zero_l[4][:3,3] - fk_zero_l[1][:3,3])

# Sau: norm(wrist - roll_joint) = 0.166m
robot_arm_length = norm(fk_zero_l[4][:3,3] - fk_zero_l[2][:3,3])
```

---

## Interface Changes

### Trước
```python
IKJointMapper.from_config(limits_path, urdf_path, human_arm_length=0.55, elbow_yaw_gain=0.3)
```

### Sau
```python
IKJointMapper.from_config(limits_path, urdf_path, elbow_yaw_gain=0.3)
# human_arm_length bị xóa — tính động
```

Tất cả call sites không truyền `human_arm_length` → không cần sửa gì bên ngoài.

---

## Files Modified

| File | Change |
|---|---|
| `gesture_joint/ik_joint_mapper.py` | Thêm `_arm_len_l/r`, EMA update, fix `[1]→[2]`, bỏ `human_arm_length` param |
| `tests/test_ik_joint_mapper.py` | Thêm test dynamic scale; cập nhật test T-pose/overhead/hanging với expectations đúng sau fix |

---

## Success Criteria

1. T-pose → `shoulder_pitch ≈ 0°`, `shoulder_roll ≈ 0°` (trước fix: pitch=64°)
2. Tay thẳng lên → `shoulder_roll > 70°` (trước: chỉ ~26°)
3. Tay thả xuống → `shoulder_roll < -70°`
4. Người tay 45cm và người tay 65cm: `shoulder_roll` cho cùng gesture chênh lệch < 5°
5. Không có test regression
