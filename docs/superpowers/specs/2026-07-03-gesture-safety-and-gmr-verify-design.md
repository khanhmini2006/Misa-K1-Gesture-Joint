# Gesture Replay Safety Hardening + GMR Pipeline Verification — Design Spec

**Date:** 2026-07-03
**Branch:** feature/csv-arm-input
**Status:** Approved

---

## Overview

Two independent workstreams, following up on the architecture review in
`2026-07-02-gmr-arm-pipeline-review.md` (Stage 5 safety gap, Stage 4 pipeline reuse).
Neither depends on the other and they can be built/run in any order.

**A — Safety hardening:** `gesture_replay.cpp` currently has no way to detect a fall
or an overheating arm motor while playing a trajectory. Its only abort condition is 5
consecutive DDS write failures (network loss). Add defense-in-depth: a fast in-process
check inside the C++ replay loop (primary), plus wiring the existing but unused
`FeedbackController` into the Python `GestureRunner` as a secondary monitor that also
surfaces the fault on the Web UI.

**B — Pipeline verification:** Confirm the existing GMR→CSV→MuJoCo path
(`sim/joint_sim.py --csv`, already implemented per
`2026-07-01-csv-arm-input-design.md`) actually works end-to-end against a real GMR
output file. MuJoCo only — no robot, no new code expected in this stream.

**Non-goals:** No robot deployment in this pass. No changes to Stage 1 (GMR filtering)
per explicit user instruction. No rebuild of Stage 2/3 (IK, velocity clamping) — those
were reviewed and confirmed already correct on 2026-07-02.

---

## A1 — Fast path: fall/overheat detection in `gesture_replay.cpp`

**Problem:** the only existing abort signal is `write_fail_count >= 5`
(`gesture_replay.cpp:317-322`), which detects DDS/network loss, not a physical fall or
a motor overheating while the arm is actively moving.

**Fix:** add two DDS subscribers alongside the existing `LowCmd` publisher, using the
same `ChannelSubscriber` pattern already verified working in
`booster_robotics_sdk/example/low_level/low_level_subscriber.cpp`:

- `rt/fall_down` (`booster::robot::b1::kTopicFallDown`) → `FallDownState::fall_down_state()`.
  Fault when state is `1` (IS_FALLING) or `2` (HAS_FALLEN).
- `rt/low_state` (`booster::robot::b1::kTopicLowState`) → `LowState::motor_state_parallel()[idx].temperature()`
  for arm joint indices 2-9. Fault when any reading is `>= 65.0f`
  (matches `GESTURE_TEMP_STOP` in `rules/gesture-safety.md`).

Both handlers set a `static volatile sig_atomic_t` flag (same style as the existing
`g_stop_requested` for SIGINT/SIGTERM), not a mutex-guarded structure — callbacks run
on a DDS callback thread and should stay minimal.

**Integration point:** the Phase 2 playback loop's existing exit check
(`gesture_replay.cpp:283-286`) gains the two new flags alongside `g_stop_requested`:

```cpp
if (g_stop_requested || g_fall_detected || g_overheat_detected) {
    if (g_fall_detected)     std::cout << "[SAFETY] Fall detected — aborting.\n";
    if (g_overheat_detected) std::cout << "[SAFETY] Overheat >= 65C — aborting.\n";
    break;
}
```

**Behavior change on trip:** normally, breaking out of Phase 2 falls through to the
"converge to final pose" step (lines 330-365) and then a 2.0s ramp-out to
`frames.back().angles`. That is correct for a normal stop/finish, but wrong for a
fall or overheat — pulling the arm further toward the trajectory's final pose while
the robot is actively falling, or continuing motion on an overheated joint, is the
opposite of what should happen. When `g_fall_detected` or `g_overheat_detected` is
set:
- Skip the converge-to-final-pose step entirely.
- Ramp out from `current_angles` (wherever the arm currently is), not
  `frames.back().angles`.
- Use the existing fast exit duration (`0.5f`, already used for `g_stop_requested` —
  extend that same ternary to cover the two new flags).

**Explicitly out of scope for A1:** touching `ClampVelocity`, `AdaptiveKp`/`AdaptiveKd`,
or the interpolation logic — those already handle velocity safety correctly per the
2026-07-02 review.

---

## A2 — Secondary monitor: wire `FeedbackController` into `GestureRunner`

**Problem:** `gesture_joint/feedback_controller.py` already implements EMA-smoothed
fall/overheat/torque fault detection (thresholds: 65°C, 25Nm) but nothing calls it —
zero references in `gesture_runner.py` or `main.py`. It exists only in the
MediaPipe-live code path (unused there in practice, per the 2026-07-02 review noting
no script imports `IKJointMapper`'s sibling wiring either).

**Fix — `gesture_runner.py`:**

```python
from gesture_joint.feedback_controller import FeedbackController

class GestureRunner:
    def __init__(self) -> None:
        ...
        self._feedback = FeedbackController()
        self._safety_task: Optional[asyncio.Task] = None
```

In `run()`, after the subprocess spawns successfully:
```python
self._feedback.start()
self._safety_task = asyncio.create_task(self._watch_safety())
```

New method, polling at 0.5s (this is a secondary net, not the real-time guard — A1
already handles the 50Hz-loop-critical case):
```python
async def _watch_safety(self) -> None:
    try:
        while self._status == "running":
            await asyncio.sleep(0.5)
            if not self._feedback.is_safe():
                fault = self._feedback.get_fault()
                await self._emit({"type": "error", "text": f"[SAFETY] {fault} — stopping."})
                await self.stop()
                break
    except asyncio.CancelledError:
        pass
```

Stop feedback + cancel the task wherever the subprocess lifecycle already ends
(`_stream_stdout`'s `finally` block, and `stop()`):
```python
self._feedback.stop()
if self._safety_task:
    self._safety_task.cancel()
    self._safety_task = None
```

**No changes to `main.py`.** `_watch_safety()` calling `self.stop()` reuses the
existing SIGTERM path, which already emits `{"type": "log", "text": "[STOPPED]..."}`
through the existing `_broadcast` → `_ws_clients` WebSocket fan-out. The new
`{"type": "error", ...}` emit before it flows through the same mechanism with no new
routes needed.

**Why two layers instead of one:** A1 (C++, in-process, same 50Hz loop that owns the
DDS publisher) is the real guard — it reacts within the control loop with no
cross-process delay. A2 (Python, SIGTERM-based) is strictly secondary: it goes through
OS signal delivery to the C++ process, so it's a full cycle slower, but it's what
surfaces the human-readable fault reason on the Web UI, and it's a second independent
check in case A1 has a bug. Neither replaces the other.

**Explicitly out of scope for A2:** merging this with `_start_joint_subscriber()`
(the existing, disabled-by-default joint-angle display subscriber). They serve
different purposes — one is safety, one is UI telemetry — and both subscribing to the
same DDS topic independently is normal pub/sub behavior, not a conflict.

---

## B — Verify GMR CSV → MuJoCo path with real data

**No new code.** `sim/joint_sim.py`'s `run_csv()` (lines 112-137) already implements
load → clip-to-URDF-limits → wall-clock-paced playback, per
`2026-07-01-csv-arm-input-design.md`. This stream just runs it.

**Step 1 — preview:**
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python3 sim/joint_sim.py --csv /home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv
```
Expected per the existing code and the file referenced in the original design spec:
`[sim] Loaded 812 frames ... duration=27.0s`, MuJoCo viewer opens, arms move through
the GMR trajectory over ~27s.

**Manual observation checklist** (no automated check for these — visual only):
- No sudden jumps/jerks — `csv_loader.py` clips angle magnitude to
  `urdf_min`/`urdf_max` but applies no velocity limiting (by design — velocity safety
  is `gesture_replay.cpp`'s `ClampVelocity`'s job at replay time, not this preview's).
  A jump here means the source data has an outlier the clip step doesn't catch.
- No joint pinned at its limit for an extended stretch — would indicate the GMR
  retargeting is asking for a pose outside the robot's reachable range.

**Step 2 — export (no robot upload):**
```bash
python3 csv_to_gesture.py --input /home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv --output /tmp/k1_arms_test.json
```
Confirm: frame count + duration printed, and the JSON matches the schema
`gesture_replay.cpp`'s `LoadGesture()` (lines 52-69) expects:
`{"metadata": {...}, "frames": [{"t": ..., "angles": {8 keys}}, ...]}`.

**Explicitly out of scope for B:** `scp` to `misa-k1.local`, running the
`gesture_replay` binary against real hardware, or the `safety-constraints.md`
pre-flight checklist (temperature, fall state, 0.8m clearance) — none of that applies
without touching the robot.

---

## Testing

**A1 (C++):** manual on-robot verification only — this matches the existing
convention for `gesture_replay.cpp`, which has no automated test suite today (no
CMake test target, no GoogleTest; verified by running the built binary on hardware
per `CLAUDE.md`'s build workflow). Adding a C++ test framework is out of scope for
this change. Verification during implementation: trigger a real or simulated fall
condition while replay is running, confirm `[SAFETY] Fall detected` prints, and
confirm ramp-out starts from the arm's actual position at the moment of detection,
not `frames.back()`. Same approach for overheat: confirm the abort fires at 65°C and
ramp-out behaves the same way.

**A2 (Python):** unit-testable without hardware — `FeedbackControllerDryRun` (already
exists, always safe) covers the happy path implicitly via existing tests in
`tests/test_feedback_controller.py`. New test for `GestureRunner._watch_safety()`
should inject a `FeedbackController`-like fake whose `is_safe()` flips to `False`
mid-run and assert `stop()` gets called and an `error` message is emitted.

**B:** manual run + visual check, per the checklist above. No new automated test —
this is a one-time verification against a specific known input file, not a
regression-guarded feature.

---

## Summary of file changes

| File | Change |
|---|---|
| `gesture_replay/gesture_replay.cpp` | Add 2 subscribers (`rt/fall_down`, `rt/low_state`), 2 flags, extend Phase 2 exit check, branch ramp-out target/duration on fault |
| `gesture_runner.py` | Add `FeedbackController` instance, `_watch_safety()` task, start/stop wiring |
| `main.py` | No changes |
| `tests/test_gesture_runner.py` | New — test `_watch_safety()` fault path (file doesn't exist yet, would be created) |
