# GMR → K1 Arm Pipeline — Architecture Review

**Date:** 2026-07-02
**Reviewer context:** Multi-agent review (`robot_review` skill) of a proposed 5-stage
GMR-retargeting-to-robot plan, checked against verified code in this repo,
`booster_robotics_sdk/`, and `/home/tdkhanh/Desktop/GMR-Booster/`.
**Status:** Reference — corrects factual errors in a proposed plan; does not itself
authorize new implementation work.

---

## Purpose

An external plan proposed a 5-stage pipeline (data filtering → inverse kinematics →
MPC trajectory optimization → C++ SDK integration → safety state machine) for driving
K1 arms from GMR (General Motion Retargeting) output. Several stages assumed APIs and
architecture that don't exist on this robot, and several stages duplicate work already
built and hardware-verified in this repo. This doc records the corrected version so
future planning starts from what's actually true.

---

## Stage 1 — Data preprocessing (GMR noise filtering)

**Reuse, don't rewrite:** `GMR-Booster/filter_motion_csv.py` already applies a
Savitzky-Golay filter tuned per motor group, not a generic one:

| Group | Window | Why |
|-------|--------|-----|
| Head | 11 | HT4438 motor, 6Nm, weak — narrow bandwidth, needs stronger filtering |
| Arms | 7 | R14 motor, 14Nm — moderate filtering |
| Legs | none | E6408 motor, 68Nm — strong enough to absorb raw noise |

**Frame conversion:** only needed when the source is live MediaPipe video. The
MediaPipe→URDF frame mapping already exists at
`gesture_joint/ik_joint_mapper.py:32-34`:
```
urdf_X = mp_Z   (forward)
urdf_Y = mp_X   (arm lateral)
urdf_Z = -mp_Y  (up = -down)
```
If the input is GMR `.pkl`/`.csv` output, the data is **already in joint space**
(`dof_pos`, 22 columns) — retargeting solved this upstream. No frame conversion needed.

---

## Stage 2 — Inverse kinematics

**Do not use full Jacobian + Damped-Least-Squares for all 4 arm joints.** Verified
physical constraint, documented in `gesture_joint/ik_joint_mapper.py:15-21`:

> `Elbow_Pitch` rotates around the forearm's own long axis (twist/swivel, like
> pronation-supination). This axis does **not** change wrist position in 3D space.
> A position-based Jacobian is rank-deficient at this joint — solving it via
> position IK will not converge or will diverge/oscillate.

Verified working approach (both `joint_mapper.py:206-249` and
`ik_joint_mapper.py:182-201`):
- IK/Jacobian only for `shoulder_pitch`, `shoulder_roll` — the 2 DOF that actually
  move wrist position.
- `elbow_pitch` solved geometrically: `acos(dot(upper_arm_n, forearm_n))`.
- `elbow_yaw` (hinge) solved via signed cross-product angle.

If the source is GMR: retargeting IK already ran inside
`GMR-Booster/general_motion_retargeting/`. The remaining work is reading `.pkl`/`.csv`
output, not writing a new solver.

---

## Stage 3 — Velocity/torque constraints

**No separate MPC / convex optimization stage needed.** Velocity and torque limiting
already runs at replay time, tuned on real hardware:

- `ClampVelocity()` — `gesture_replay/gesture_replay.cpp:119-132` — per-joint delta
  clamp: shoulder 1.5 rad/s, elbow 2.0 rad/s (matches `rules/gesture-safety.md`).
- Velocity-adaptive PD — same file, `AdaptiveKp`/`AdaptiveKd`
  (lines 99-104): `kp` 60→8, `kd` 5→30 as `|velocity|` increases — arm gets softer
  and more damped the faster it's asked to move.

Adding an offline MPC layer on top risks two independent velocity-limiting layers
(MPC + `ClampVelocity`) interacting unpredictably — MPC smoothing upstream could mask
the exact input irregularities `ClampVelocity` exists to catch. If extra offline
smoothing is wanted, Stage 1's Savitzky-Golay filter is the right place for it, not a
new optimizer.

---

## Stage 4 — Integration

**Does not exist, don't build against these:**
- ROS2 topic `/booster/joint_cmds`
- API `arm->setJointPositions(q_des)`

**What actually exists** (verified in `booster_robotics_sdk/example/high_level/`,
`map/communication-map.md:69`):
- Arm commands go over a **DDS topic**, `rt/joint_ctrl`
  (`ChannelPublisher<booster_interface::msg::LowCmd>`,
  `b1_api_const.hpp:10`) — not ROS2.
- Must acquire control first:
  `B1LocoClient::SendApiRequest(kUpperBodyCustomControl=2030, {"start":true})`
  (`b1_loco_client.hpp:491`), robot must be in `kWalking` (not `kDamping`).
- Not a streaming/callback architecture. It's a **batch player**: load all frames
  up front, then a fixed 50Hz loop indexes by wall-clock `elapsed` time and
  interpolates between the two bracketing frames
  (`gesture_replay.cpp:282-327`).

**Existing pipeline — reuse, don't rebuild:**
1. GMR `.pkl` → `GMR-Booster/scripts/pkl_to_gesture_json.py` → gesture JSON directly.
2. GMR 8-joint `.csv` → `gesture_joint/csv_loader.py` (validates + clips to
   `urdf_min`/`urdf_max`) → preview via `sim/joint_sim.py --csv` (MuJoCo, before
   trusting the trajectory) → `csv_to_gesture.py` → gesture JSON.

Both paths land on the same JSON format, consumed by the existing
`gesture_replay.cpp` binary (upload via Web UI drag-drop or `scp`). No new
robot-side code needed for either GMR input path.

---

## Stage 5 — State machine & safety

**Already correct:** Phase 1 in `gesture_replay.cpp:257-266` ramps weight 0→0.5 over
1.5s holding the first frame before any motion starts — never jumps straight to
`q_start`.

**Real gap (verified by grep, not assumed):** `gesture_replay.cpp` has **no
subscriber** for `/fall_down` or motor `temperature`. Its only failsafe is counting
consecutive DDS write failures (≥5 → abort, lines 317-322), which only detects
network loss — not a fall or overheating arm.

Meanwhile `gesture_joint/feedback_controller.py` already implements exactly this
(`FeedbackController`: EMA-smoothed fall/overheat/torque fault detection, 65°C /
25Nm thresholds) — but it is **not called** from `gesture_runner.py` or `main.py`
(confirmed: zero references in either file).

**Correct next step is wiring, not building from scratch:** connect the existing
`FeedbackController` into `GestureRunner`, and/or add a direct fall/temperature
subscriber inside `gesture_replay.cpp` itself — the C++ process is what holds the
DDS publisher and can react in the same control loop; an external Python monitor
watching a subprocess cannot intervene in time.

---

## Known, already-flagged risk (unchanged by this review)

`gesture_replay.cpp`'s `kArmLimits` (lines 24-33) is a hardcoded array, separate from
and not synced to `gesture_joint/configs/joint_limits.yaml`. A trajectory that
previews clean in MuJoCo is not guaranteed byte-identical to what the real robot
enforces per joint. Already documented in this repo's `CLAUDE.md` and
`docs/superpowers/specs/2026-07-01-csv-arm-input-design.md`; not a new finding, but
relevant to any GMR pipeline work since it affects every trajectory that reaches the
robot through this path.

---

## Summary table

| Plan stage | Proposed | Verified reality | Action |
|---|---|---|---|
| 1. Filtering | New Savitzky-Golay | Already exists, per-motor tuned | Reuse `filter_motion_csv.py` |
| 2. IK | Full Jacobian+DLS, 4 joints/arm | Elbow_Pitch is wrist-invariant (twist axis) | IK for shoulder only; geometric elbow |
| 3. Trajectory opt | New convex MPC | `ClampVelocity` + adaptive PD already tuned live | Don't add; risk of double-limiting |
| 4. Integration | ROS2 topic + `setJointPositions()` | DDS `rt/joint_ctrl`, batch player, API 2030 | Reuse existing CSV/JSON→`gesture_replay.cpp` path |
| 5. Safety | "write a monitor thread" | `FeedbackController` exists, unwired | Wire it in; don't rebuild |
