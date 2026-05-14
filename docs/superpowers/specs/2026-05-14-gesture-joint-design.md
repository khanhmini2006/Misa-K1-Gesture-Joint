# Gesture Imitation Joint-Based — Design Spec

**Date:** 2026-05-14
**Project:** Misa-K1-Gesture-Joint
**Status:** Approved

---

## Goal

Rebuild gesture imitation pipeline sử dụng **joint-angle-based control** (ArmController SDK) thay vì Cartesian end-effector (MoveHandEndEffectorV2). Tạo folder mới `Misa-K1-Gesture-Joint/` hoàn toàn độc lập.

---

## Lý do chuyển sang joint-based

| Vấn đề cũ (Cartesian) | Giải pháp (Joint-based) |
|----------------------|------------------------|
| Workspace limits không có trong docs | URDF joint limits rõ ràng |
| IK ước tính không chính xác | Không cần IK — direct joint control |
| MuJoCo sim không khớp URDF | Joint angles feed trực tiếp vào MuJoCo |
| X axis unreliable (depth) | Bỏ hoàn toàn — chỉ dùng Y/Z axes |

---

## K1 Geek Arm Joints (4 DOF mỗi tay)

> ⚠️ SDK `ArmJoint` enum có tên nhầm. Index quan trọng, không phải tên.

| Physical Joint | SDK Enum | Index | URDF Name | Điều khiển? |
|---------------|----------|-------|-----------|------------|
| Shoulder Pitch | kLeftPitch | 2 | ALeft_Shoulder_Pitch | ✅ |
| Shoulder Roll | kLeftRoll | 3 | Left_Shoulder_Roll | ✅ |
| **Elbow Pitch** | **kLeftYaw** | **4** | **Left_Elbow_Pitch** | **✅** |
| Elbow Yaw (forearm rotation) | kLeftElbow | 5 | Left_Elbow_Yaw | ❌ fixed=0 |
| Shoulder Pitch | kRightPitch | 6 | ARight_Shoulder_Pitch | ✅ |
| Shoulder Roll | kRightRoll | 7 | Right_Shoulder_Roll | ✅ |
| **Elbow Pitch** | **kRightYaw** | **8** | **Right_Elbow_Pitch** | **✅** |
| Elbow Yaw (forearm rotation) | kRightElbow | 9 | Right_Elbow_Yaw | ❌ fixed=0 |

**Active: 3 joints × 2 arms + 2 head = 8 DOF controlled.**

---

## Pipeline

```
BGR frame (camera)
    │
    ▼ AsyncPoseEstimator (MediaPipe LIVE_STREAM)
PoseResult: shoulder, elbow, wrist (3D world, Y-DOWN)
    │
    ▼ JointMapper.compute(pose)
JointAngles {
  l_shoulder_pitch, l_shoulder_roll, l_elbow_pitch,
  r_shoulder_pitch, r_shoulder_roll, r_elbow_pitch,
  head_pitch, head_yaw
}
    │
    ▼ OneEuroFilter.update(angles)   [per joint]
JointAngles (smoothed, adaptive)
    │
    ├──▶ ArmController.send()    → robot thật
    └──▶ MuJoCo viewer           → sim (joint angles trực tiếp)
```

---

## Thuật toán JointMapper (Kalidokit + Body Proportion)

### MediaPipe World Frame (verified từ raw data)
- Origin: hip midpoint
- **X+: person's LEFT** (camera's right)
- **Y: pointing DOWN** (shoulder.y < 0, head.y most negative)
- Z+: toward camera

### Công thức

```python
# Step 1: Extract vectors
upper_arm = elbow - shoulder      # MediaPipe frame
forearm   = wrist  - elbow

# Step 2: Normalize (body proportion correction)
upper_arm_n = upper_arm / norm(upper_arm)
forearm_n   = forearm   / norm(forearm)

# Step 3: Compute angles
# Shoulder Pitch: swing forward/backward (sagittal plane)
shoulder_pitch = atan2(-upper_arm_n.z, upper_arm_n.y)
#   arm forward (z-) → pitch positive
#   arm down   (y+)  → pitch ~0 (HOME)

# Shoulder Roll: raise/lower sideways (frontal plane)
shoulder_roll_left  = atan2(-upper_arm_n.x, upper_arm_n.y)
shoulder_roll_right = atan2( upper_arm_n.x, upper_arm_n.y)
#   arm lateral (x± big) → roll large
#   arm down   (y+ big)  → roll ~0 (HOME)

# Elbow Pitch: bend angle
elbow_pitch = acos(clamp(dot(upper_arm_n, forearm_n), -1, 1))
#   straight arm → 0 rad
#   fully bent   → π rad

# Head (reuse từ cũ, đã verify)
head_yaw   = atan2(ear_vec.z, ear_vec.x) * 0.5
head_pitch = atan2(nose_vec.y, |nose_vec.z|) * 0.6

# Step 4: Apply body proportion scale (optional, for calibration)
# Step 5: Clip vào safe limits từ joint_limits.yaml
```

### HOME position (verified từ MuJoCo FK)
- `l_shoulder_roll = -1.570 rad` → arm pointing down (arms-at-sides)
- `r_shoulder_roll = +1.570 rad` → mirror

---

## OneEuro Filter

Adaptive low-pass filter — ưu điểm so với EMA:

| | EMA | OneEuro |
|--|-----|---------|
| Lag khi di chuyển nhanh | Cao | Thấp (cutoff tăng) |
| Noise khi đứng yên | Có | Lọc tốt (cutoff thấp) |
| Params | 1 (alpha) | 2 (min_cutoff, beta) |

**Params:** `min_cutoff=0.8Hz`, `beta=0.01`

---

## URDF Joint Limits & Safety

| Joint | URDF min | URDF max | Safe min | Safe max | HOME |
|-------|---------|---------|---------|---------|------|
| l_shoulder_pitch | −3.316 | +1.220 | −1.570 | +1.220 | 0.0 |
| l_shoulder_roll | −1.740 | +1.570 | −1.570 | +1.000 | −1.570 |
| l_elbow_pitch | −2.270 | +2.270 | 0.000 | +2.000 | 0.0 |
| r_shoulder_pitch | −3.316 | +1.220 | −1.570 | +1.220 | 0.0 |
| r_shoulder_roll | −1.570 | +1.740 | −1.000 | +1.570 | +1.570 |
| r_elbow_pitch | −2.270 | +2.270 | 0.000 | +2.000 | 0.0 |

---

## Folder Structure

```
Misa-K1-Gesture-Joint/
├── gesture_joint/
│   ├── __init__.py
│   ├── pose_estimator.py      # copy từ Misa-K1-Imitation
│   ├── joint_mapper.py        # NEW: landmarks → joint angles
│   ├── one_euro_filter.py     # NEW: adaptive per-joint smoother
│   ├── arm_controller.py      # NEW: wrap SDK ArmController + RotateHead
│   └── configs/
│       ├── joint_limits.yaml  # URDF limits + safety + HOME
│       ├── mapper_params.yaml # body proportion, OneEuro params
│       └── pose_landmarker_lite.task  # MediaPipe model
├── sim/
│   ├── joint_sim.py           # MuJoCo: joint angles trực tiếp
│   └── input_source.py        # copy từ Misa-K1-Imitation
├── tests/
│   ├── test_joint_mapper.py
│   └── test_one_euro_filter.py
├── demo_joint.py              # camera + skeleton + joint panel + MuJoCo
└── requirements.txt
```

---

## Control Flow (ArmController)

```python
# Activation sequence (từ arm_controller.hpp)
arm = ArmController(ip)           # gọi UpperBodyCustomControl(true) tự động
arm.ControlArm(kLeftPitch,  sp_l, 80)
   .ControlArm(kLeftRoll,   sr_l, 80)
   .ControlArm(kLeftYaw,    ep_l, 80)   # kLeftYaw = Elbow Pitch
   .ControlArm(kRightPitch, sp_r, 80)
   .ControlArm(kRightRoll,  sr_r, 80)
   .ControlArm(kRightYaw,   ep_r, 80)   # kRightYaw = Elbow Pitch
   .Finish()                            # blocking ~80ms
# + client.RotateHead(head_pitch, head_yaw)

# Deactivation: arm.Close() → UpperBodyCustomControl(false) tự động
```

---

## Testing Strategy

- `test_joint_mapper.py`: test angles với synthetic poses (arm down, arm up, arm sideways)
- `test_one_euro_filter.py`: test adaptive behavior — noise rejection vs lag
- `sim/joint_sim.py`: visual verify trên MuJoCo trước khi lên robot

---

## Out of Scope

- Stereo depth refinement (Phase 2, xem ROBOT_NOTES.md)
- Elbow Yaw / forearm rotation (monocular không đo được)
- Leg joints (không điều khiển)
