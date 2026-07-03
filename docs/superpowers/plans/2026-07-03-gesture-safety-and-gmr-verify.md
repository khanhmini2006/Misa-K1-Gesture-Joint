# Gesture Replay Safety Hardening + GMR Pipeline Verification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add fall/overheat detection to the C++ gesture replay binary (primary safety
guard) and to the Python web-service wrapper (secondary monitor + UI surfacing), then
verify the existing GMR CSV→MuJoCo preview path against a real GMR output file.

**Architecture:** Two independent workstreams. Workstream A adds two DDS subscribers
(`rt/fall_down`, `rt/low_state`) directly inside `gesture_replay.cpp`'s existing
control loop, plus wires the already-written-but-unused `FeedbackController` into
`GestureRunner` as a secondary async monitor. Workstream B runs the existing
`sim/joint_sim.py --csv` path against a real GMR CSV file — no new code, verification
only.

**Tech Stack:** C++17 (existing `gesture_replay.cpp`, DDS via `booster_robotics_sdk`),
Python 3.13 + asyncio (existing `gesture_runner.py`), pytest, MuJoCo (existing
`sim/joint_sim.py`).

**Spec reference:** `docs/superpowers/specs/2026-07-03-gesture-safety-and-gmr-verify-design.md`

---

## Scope note on C++ testing

`gesture_replay.cpp` has no automated test suite today — no CMake test target, no
GoogleTest, verified by inspecting `gesture_replay/CMakeLists.txt` (single
`add_executable`, no `enable_testing()`/`add_test()`) and the repo's `CLAUDE.md`
build workflow, which documents on-robot manual builds only. Task 1-4 below therefore
follow a compile-and-manually-verify cycle instead of automated red/green tests, to
match existing project convention. This does not apply to Workstream A2 (Python),
which already has `pytest` infrastructure and gets real automated tests.

## Full file list

- Modify: `gesture_replay/gesture_replay.cpp`
- Modify: `gesture_runner.py`
- Create: `tests/test_gesture_runner.py`
- (Verification only, no file changes): `sim/joint_sim.py`, `csv_to_gesture.py`

---

### Task 1: Add fall-down and overheat DDS subscribers to `gesture_replay.cpp`

**Files:**
- Modify: `gesture_replay/gesture_replay.cpp:1-40` (includes and globals section)

- [ ] **Step 1: Add required includes**

At the top of `gesture_replay/gesture_replay.cpp`, alongside the existing
`#include <booster/idl/b1/LowCmd.h>` and `#include <booster/idl/b1/MotorCmd.h>`
(currently lines 10-11), add:

```cpp
#include <booster/idl/b1/FallDownState.h>
#include <booster/idl/b1/LowState.h>
#include <booster/robot/channel/channel_subscriber.hpp>
```

- [ ] **Step 2: Add fall-down and overheat detection globals**

Immediately after the existing `on_signal` definition (currently lines 20-21:
`static volatile sig_atomic_t g_stop_requested = 0; static void on_signal(int) { g_stop_requested = 1; }`),
add:

```cpp
// Fall-down monitor — independent from the DDS write-failure check below,
// which only catches network loss, not a physical fall.
static volatile sig_atomic_t g_fall_detected = 0;
void OnFallDown(const void* msg) {
    auto* s = static_cast<const booster_interface::msg::FallDownState*>(msg);
    auto state = s->fall_down_state();
    if (state == booster_interface::msg::IS_FALLING ||
        state == booster_interface::msg::HAS_FALLEN) {
        g_fall_detected = 1;
    }
}

// Overheat monitor on the 8 arm joints (motor_state_parallel indices 2-9).
static volatile sig_atomic_t g_overheat_detected = 0;
static const std::array<int, 8> kArmMotorIdx = {2, 3, 4, 5, 6, 7, 8, 9};
static const float kOverheatStopC = 65.f;  // matches GESTURE_TEMP_STOP in rules/gesture-safety.md
void OnLowState(const void* msg) {
    auto* s = static_cast<const booster_interface::msg::LowState*>(msg);
    const auto& motors = s->motor_state_parallel();
    for (int idx : kArmMotorIdx) {
        if (idx < static_cast<int>(motors.size()) &&
            motors[idx].temperature() >= kOverheatStopC) {
            g_overheat_detected = 1;
            return;
        }
    }
}
```

- [ ] **Step 3: Register the subscribers in `main()`**

In `main()`, immediately after the existing publisher setup block (currently lines
244-247:
```cpp
booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd> pub;
pub.reset(new booster::robot::ChannelPublisher<booster_interface::msg::LowCmd>(
    std::string(kTopicJointCtrl)));
pub->InitChannel();
```
), add:

```cpp
booster::robot::ChannelSubscriber<booster_interface::msg::FallDownState>
    fall_sub(booster::robot::b1::kTopicFallDown, OnFallDown);
fall_sub.InitChannel();

booster::robot::ChannelSubscriber<booster_interface::msg::LowState>
    lowstate_sub(booster::robot::b1::kTopicLowState, OnLowState);
lowstate_sub.InitChannel();
```

- [ ] **Step 4: Compile to verify syntax (on dev machine, x86_64 libs)**

Run:
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/gesture_replay
mkdir -p build-x86 && cd build-x86
cmake .. -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-I/home/tdkhanh/Desktop/Booster/booster_robotics_sdk/include -I/home/tdkhanh/Desktop/Booster/booster_robotics_sdk/third_party/include" \
  -DCMAKE_EXE_LINKER_FLAGS="-L/home/tdkhanh/Desktop/Booster/booster_robotics_sdk/lib/x86_64 -L/home/tdkhanh/Desktop/Booster/booster_robotics_sdk/third_party/lib/x86_64"
make
```
Expected: builds without error. This is a syntax/type-check only — the resulting
binary is x86_64 and will not run against the real robot (arm-side DDS traffic);
it exists solely to catch compile errors before pushing to the robot for a real
build. If `cmake`/`make` fails on include or link paths unrelated to this change
(e.g. pre-existing path assumptions in `CMakeLists.txt` for the aarch64-only
robot build), skip local compilation and defer to Step 5's on-robot build instead —
note this in the task result so Task 2 knows compilation wasn't locally verified.

- [ ] **Step 5: Commit**

```bash
git add gesture_replay/gesture_replay.cpp
git commit -m "feat: add fall-down and overheat DDS subscribers to gesture_replay"
```

---

### Task 2: Wire fall/overheat flags into the Phase 2 exit check and branch ramp-out behavior

**Files:**
- Modify: `gesture_replay/gesture_replay.cpp` (Phase 2 loop, Phase 3 ramp-out)

- [ ] **Step 1: Extend the Phase 2 exit check**

Find the existing exit check inside the `while (true)` playback loop (currently
lines 283-286):
```cpp
if (g_stop_requested) {
    std::cout << "[INFO] Stop requested — ending playback early.\n";
    break;
}
```

Replace with:
```cpp
if (g_stop_requested || g_fall_detected || g_overheat_detected) {
    if (g_fall_detected) {
        std::cout << "[SAFETY] Fall detected — aborting playback.\n";
    } else if (g_overheat_detected) {
        std::cout << "[SAFETY] Arm motor overheat (>= " << kOverheatStopC
                   << "C) — aborting playback.\n";
    } else {
        std::cout << "[INFO] Stop requested — ending playback early.\n";
    }
    break;
}
```

- [ ] **Step 2: Skip the converge-to-final-pose step on a safety fault**

Find the converge step's loop guard (currently lines 341:
`for (; converge_step < kConvergeSteps && !g_stop_requested; ++converge_step) {`
— this is the loop that pulls `current_angles` toward `frames.back().angles` before
Phase 3). Replace the condition:

```cpp
for (; converge_step < kConvergeSteps && !g_stop_requested &&
       !g_fall_detected && !g_overheat_detected; ++converge_step) {
```

This ensures a fall or overheat skips convergence entirely — the arm should not be
pulled further toward the trajectory's final pose while actively falling or
overheating.

- [ ] **Step 3: Branch ramp-out target and duration on safety fault**

Find the Phase 3 ramp-out block (currently lines 368-376):
```cpp
float exit_duration = g_stop_requested ? 0.5f : 2.0f;
std::cout << "[INFO] Phase 3: releasing arm control (" << exit_duration << "s)...\n";
const int kExitSteps = static_cast<int>(exit_duration / kControlDt);
const std::array<float, 8> kZeroDqExit = {};
for (int i = 0; i < kExitSteps; ++i) {
    float weight = 1.f - static_cast<float>(i) / kExitSteps;
    PublishCmd(pub, msg, frames.back().angles, kZeroDqExit, kBaseKp[0], kBaseKd[0], weight);
    std::this_thread::sleep_for(kSleep);
}
```

Replace with:
```cpp
bool safety_fault = g_fall_detected || g_overheat_detected;
float exit_duration = (g_stop_requested || safety_fault) ? 0.5f : 2.0f;
std::cout << "[INFO] Phase 3: releasing arm control (" << exit_duration << "s)...\n";
const int kExitSteps = static_cast<int>(exit_duration / kControlDt);
const std::array<float, 8> kZeroDqExit = {};
// On a safety fault, ramp out from wherever the arm currently is
// (current_angles) rather than pulling it toward the trajectory's final
// pose — continuing motion toward frames.back() while falling or
// overheated is the opposite of what should happen.
const std::array<float, 8>& exit_target = safety_fault ? current_angles : frames.back().angles;
for (int i = 0; i < kExitSteps; ++i) {
    float weight = 1.f - static_cast<float>(i) / kExitSteps;
    PublishCmd(pub, msg, exit_target, kZeroDqExit, kBaseKp[0], kBaseKd[0], weight);
    std::this_thread::sleep_for(kSleep);
}
```

- [ ] **Step 4: Compile to verify (same x86_64 syntax-check build as Task 1, or on-robot build)**

Run:
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/gesture_replay/build-x86
make
```
Expected: builds without error.

- [ ] **Step 5: Manual verification (requires robot or a way to publish a fake FallDownState/LowState message)**

This step cannot be automated (no test harness exists for this binary — see Scope
note above). During deployment/testing on the robot:
1. Start a gesture replay with a long trajectory.
2. Trigger a real fall condition (or, if a safe test fixture exists for publishing
   synthetic `rt/fall_down` messages, use that instead of a real fall).
3. Confirm the console prints `[SAFETY] Fall detected — aborting playback.`
4. Confirm the arm ramps out from its current position (not the trajectory's final
   frame) over roughly 0.5s.
5. Repeat conceptually for overheat by confirming the `>= 65.0f` check compiles
   and the log line `[SAFETY] Arm motor overheat (>= 65C)...` is reachable — actually
   forcing a motor past 65°C is not a safe or practical test and is not required;
   code-review of the condition is sufficient here.

- [ ] **Step 6: Commit**

```bash
git add gesture_replay/gesture_replay.cpp
git commit -m "feat: abort gesture replay early on fall or overheat, ramp out from current position"
```

---

### Task 3: Wire `FeedbackController` into `GestureRunner` as a secondary monitor

**Files:**
- Modify: `gesture_runner.py`
- Test: `tests/test_gesture_runner.py` (new)

- [ ] **Step 1: Write the failing test**

Create `tests/test_gesture_runner.py`. This test uses a fake `FeedbackController`
substitute (not the real SDK-backed one, since no SDK is available on the dev
machine) injected via a constructor parameter, so `GestureRunner` needs a small
constructor change to accept it — that change is made in Step 3.

```python
"""Tests for GestureRunner's safety-monitor wiring (no real subprocess or SDK)."""
import sys
sys.path.insert(0, '.')
import asyncio
import pytest

from gesture_runner import GestureRunner


class _FakeFeedback:
    """Stand-in for FeedbackController — starts safe, can be flipped unsafe."""
    def __init__(self):
        self.started = False
        self.stopped = False
        self._safe = True
        self._fault = ""

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def is_safe(self):
        return self._safe

    def get_fault(self):
        return self._fault

    def trip(self, fault: str):
        self._safe = False
        self._fault = fault


@pytest.mark.asyncio
async def test_watch_safety_stops_runner_on_fault():
    runner = GestureRunner()
    fake = _FakeFeedback()
    runner._feedback = fake

    emitted = []
    async def _capture(msg):
        emitted.append(msg)
    runner.set_message_callback(_capture)

    runner._status = "running"
    fake.trip("overheat")

    task = asyncio.create_task(runner._watch_safety())
    await asyncio.sleep(0.6)  # one poll cycle (0.5s) plus margin
    runner._status = "idle"   # allow the watch loop to exit on its own
    await asyncio.wait_for(task, timeout=1.0)

    error_msgs = [m for m in emitted if m.get("type") == "error"]
    assert len(error_msgs) == 1
    assert "overheat" in error_msgs[0]["text"]


@pytest.mark.asyncio
async def test_watch_safety_does_nothing_while_safe():
    runner = GestureRunner()
    fake = _FakeFeedback()
    runner._feedback = fake

    emitted = []
    async def _capture(msg):
        emitted.append(msg)
    runner.set_message_callback(_capture)

    runner._status = "running"
    task = asyncio.create_task(runner._watch_safety())
    await asyncio.sleep(0.6)
    runner._status = "idle"
    await asyncio.wait_for(task, timeout=1.0)

    assert emitted == []
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint && python3 -m pytest tests/test_gesture_runner.py -v`

Expected: FAIL. Two likely failure modes, both acceptable at this stage:
- `AttributeError: 'GestureRunner' object has no attribute '_watch_safety'`
- Or a collection error if `pytest-asyncio` is not installed (`Failed: async def functions are not natively supported`)

If it's the `pytest-asyncio` collection error, run:
```bash
pip install pytest-asyncio
```
Then re-run the test — it should now fail with the `_watch_safety` `AttributeError`
instead, confirming the test harness itself works and the only remaining failure is
the missing implementation.

- [ ] **Step 3: Add `pytest-asyncio` config (if not already present)**

Check whether `pytest.ini`/`pyproject.toml`/`setup.cfg` exists in the repo root:
```bash
ls /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/pytest.ini /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/pyproject.toml 2>/dev/null
```
If neither exists (matches this repo's documented convention — `CLAUDE.md` states
"No `pytest.ini`/`pyproject.toml`, pytest runs with defaults"), create a minimal
`pytest.ini` in the repo root so `@pytest.mark.asyncio` tests are recognized without
needing `asyncio_mode` boilerplate on every test:

```ini
[pytest]
asyncio_mode = auto
```

- [ ] **Step 4: Write minimal implementation in `gesture_runner.py`**

Add the import near the top of the file, alongside the existing imports (currently
lines 1-9):
```python
from gesture_joint.feedback_controller import FeedbackController
```

In `GestureRunner.__init__` (currently lines 39-45), add two new attributes:
```python
def __init__(self) -> None:
    self._proc: Optional[asyncio.subprocess.Process] = None
    self._status: str = "idle"   # idle | running | done | error
    self._active_file: Optional[str] = None
    self._on_message: Optional[Callable] = None  # async callback(dict)
    self._joint_task: Optional[asyncio.Task] = None
    self._last_error: Optional[str] = None
    self._feedback = FeedbackController()
    self._safety_task: Optional[asyncio.Task] = None
```

In `run()`, after the existing subprocess-spawn success path — right after the line
`self._joint_task = asyncio.create_task(self._start_joint_subscriber())` (currently
line 91) — add:
```python
self._feedback.start()
self._safety_task = asyncio.create_task(self._watch_safety())
```

Add the new method anywhere after `_start_joint_subscriber` (e.g. right before
`status_dict`):
```python
async def _watch_safety(self) -> None:
    """Secondary safety monitor — polls FeedbackController.is_safe() while
    a replay is running. This is a backup to the C++ replay binary's own
    in-process fall/overheat check (which reacts within its 50Hz loop);
    this Python-side check goes through SIGTERM to the subprocess, so it
    is a full cycle slower and exists as a second independent guard plus
    the mechanism that surfaces a human-readable fault on the Web UI.
    """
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

Update `_stream_stdout`'s `finally` block (currently lines 137-141) to also stop
feedback:
```python
finally:
    self._proc = None
    self._feedback.stop()
    if self._joint_task:
        self._joint_task.cancel()
        self._joint_task = None
    if self._safety_task:
        self._safety_task.cancel()
        self._safety_task = None
```

Update `stop()` (currently lines 143-165) to also stop feedback in both the
"process running" branch and the "already idle" branch. The running branch
(currently lines 144-158):
```python
async def stop(self) -> None:
    if self._proc and self._status == "running":
        try:
            self._proc.send_signal(signal.SIGTERM)
            await asyncio.wait_for(self._proc.wait(), timeout=3.0)
        except (ProcessLookupError, asyncio.TimeoutError):
            if self._proc:
                self._proc.kill()
        self._feedback.stop()
        if self._joint_task:
            self._joint_task.cancel()
            self._joint_task = None
        if self._safety_task:
            self._safety_task.cancel()
            self._safety_task = None
        self._status = "idle"
        self._active_file = None
        self._last_error = None
        self._proc = None
        await self._emit({"type": "log", "text": "[STOPPED] Gesture stopped."})
    elif self._status != "idle":
        self._feedback.stop()
        self._status = "idle"
        self._active_file = None
        self._last_error = None
        self._proc = None
        await self._emit({"type": "log", "text": "[STOPPED] Gesture already finished."})
```

- [ ] **Step 5: Run test to verify it passes**

Run: `cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint && python3 -m pytest tests/test_gesture_runner.py -v`
Expected: both tests PASS.

- [ ] **Step 6: Run the full existing test suite to check for regressions**

Run: `cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint && python3 -m pytest tests/ -v`
Expected: all tests pass, including the pre-existing
`tests/test_feedback_controller.py` (unaffected by this change) and the new
`tests/test_gesture_runner.py`.

- [ ] **Step 7: Commit**

```bash
git add gesture_runner.py tests/test_gesture_runner.py pytest.ini
git commit -m "feat: wire FeedbackController into GestureRunner as secondary safety monitor"
```

(Omit `pytest.ini` from the `git add` if it already existed before Step 3.)

---

### Task 4: Verify GMR CSV → MuJoCo preview path with real data

**Files:** none modified — verification only.

- [ ] **Step 1: Confirm the input file exists**

Run:
```bash
ls -la /home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv
```
Expected: file exists (previously confirmed present, 181.8K).

- [ ] **Step 2: Run the MuJoCo preview**

Run:
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python3 sim/joint_sim.py --csv /home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv
```
Expected console output: a line like
`[sim] Loaded 812 frames from /home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv, duration=27.0s`
followed by periodic `[sim] frame N/812  t=X.XXs` lines, and a MuJoCo viewer window
opens showing the K1 model.

- [ ] **Step 3: Manually observe the playback**

While the viewer runs, watch for:
- Sudden jumps or jerks in arm motion (would indicate an outlier in the source CSV
  that the URDF-limit clip in `csv_loader.py` doesn't catch, since that clip bounds
  angle magnitude only, not velocity).
- Any joint visibly pinned at its limit for an extended stretch (would indicate the
  GMR retargeting is asking for a pose outside the robot's reachable range).

Record what was observed (clean playback, or specific issues found) — this is a
verification task, not a fix task; if issues are found, do not attempt to fix them
as part of this plan. Report them so a follow-up plan can be scoped.

- [ ] **Step 4: Export to gesture JSON and confirm schema**

Run:
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python3 csv_to_gesture.py --input /home/tdkhanh/Desktop/GMR-Booster/cmw-tiktok/k1_arms.csv --output /tmp/k1_arms_test.json
```
Expected output: a line reporting frame count and duration (matching the counts from
Step 2), and exit code 0.

Confirm the output file has the expected shape:
```bash
python3 -c "
import json
with open('/tmp/k1_arms_test.json') as f:
    data = json.load(f)
assert 'metadata' in data
assert 'frames' in data
assert len(data['frames']) > 0
frame = data['frames'][0]
assert 't' in frame
assert 'angles' in frame
expected_keys = {'l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow_pitch', 'l_elbow_yaw',
                 'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow_pitch', 'r_elbow_yaw'}
assert set(frame['angles'].keys()) == expected_keys, frame['angles'].keys()
print('Schema OK:', len(data['frames']), 'frames,', data['metadata'])
"
```
Expected: prints `Schema OK: 812 frames, {...}` with no assertion errors.

- [ ] **Step 5: Clean up the test output**

```bash
rm /tmp/k1_arms_test.json
```

No commit for this task — no files were changed, this was verification only. Record
the outcome (clean pass, or specific observations from Step 3) in the final report
to the user.

---

## Explicitly out of scope (per spec)

- No changes to Stage 1 (GMR/motion filtering) — explicit user instruction.
- No changes to `ClampVelocity`, `AdaptiveKp`/`AdaptiveKd`, or interpolation logic in
  `gesture_replay.cpp` — already reviewed and confirmed correct.
- No changes to `main.py` — the WebSocket broadcast path already handles the new
  `error` message type with no route changes needed.
- No robot deployment, `scp`, or on-robot `gesture_replay` execution as part of
  Task 4 — MuJoCo preview only.
- No merging of the new `FeedbackController` wiring with the existing
  `_start_joint_subscriber` (disabled-by-default joint-angle telemetry) — different
  purposes, both may independently subscribe to the same DDS topics.

---

## Self-review notes

- **Spec coverage:** A1 (Task 1-2), A2 (Task 3), B (Task 4) — all three spec sections
  have a corresponding task. The spec's "Testing" section for A1 (manual on-robot
  verification, no automated suite) is reflected in Task 2 Step 5 and the Scope note
  at the top of this plan.
- **Placeholder scan:** no TBD/TODO; the one conditional branch (Task 1 Step 4, local
  x86_64 compile) gives an explicit fallback instruction rather than leaving it open.
- **Type consistency:** `g_fall_detected`/`g_overheat_detected` (Task 1) are the exact
  names used in the Task 2 exit-check, converge-loop guard, and ramp-out branch.
  `_feedback`/`_safety_task` (Task 3) match between `__init__`, `run()`, `stop()`, and
  `_stream_stdout`'s `finally` block. `FallDownStateType` enum values
  (`IS_FALLING`, `HAS_FALLEN`) are used consistently and match the actual SDK header
  (`booster_robotics_sdk/include/booster/idl/b1/FallDownState.h`), not the plain
  integers `1`/`2` that appear only in comments for human cross-reference against
  `rules/gesture-safety.md`'s documented state table.
