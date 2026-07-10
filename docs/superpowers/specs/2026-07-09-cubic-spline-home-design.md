# Gesture Replay: Cubic Spline + Home Position — Design Spec

**Date:** 2026-07-09
**Branch:** upgrade-getsure
**Status:** Approved

---

## Overview

Eliminate dynamic shock (torque spikes) at both ends of gesture replay. Replace the current blind `frames[0].angles` Phase 1 command and the weight-drop Phase 3 release with cubic-spline joint-space interpolation anchored to the firmware's actual holding position (θ_home). Pivot the C++ binary from one-shot to daemon mode so the Web UI can command Activate → Run → Home → Deactivate as a lifecycle.

**Non-goals:** Changes to Phase 2 playback interpolation, ClampVelocity, AdaptiveKp/Kd, DDS subscriber architecture, recording format, or the frontend visual design. No robot deployment in this design pass.

---

## A — Root Cause

**Phase 1 (current):** Sends `q = frames[0].angles` from step zero with no knowledge of where the arm physically is. Between replays, Phase 3 leaves the arm at `frames.back().angles` — which for `arms.json` is 121° (shoulder) / 135° (elbow) away from `frames[0].angles`. Even with a weight ramp, the commanded `q` sees the full position delta from the first DDS message.

**Phase 3 (current):** Ramps weight 1→0 while holding `frames.back().angles`, then `UpperBodyCustomControl(false)`. The firmware's internal PD targets its natural holding position (θ_home), which is NOT `frames.back().angles`. The position error `θ_home - frames.back()` creates a torque spike when the firmware re-engages.

Both are step-jumps in reference trajectory. A PID loop sees `τ = Kp·Δθ`, and Δθ of 135° creates torque vastly outside safe limits.

---

## B — Solution: Snapshotted Cubic Spline (Cách B)

### B1 — Firmware position snapshot

Immediately after `UpperBodyCustomControl(true)`, when weight is still 0 and the firmware is still fully in control, read the 8 arm joint positions from `rt/low_state`. This is θ_home — the position the firmware naturally holds. Store it in memory and to `/tmp/gesture_home.bin` (32 bytes, 8 float32 values, no JSON).

This is the only "home" position that matters: it's wherever the firmware put the arm before we took over. No config, no hardcode, no manual measurement needed.

### B2 — Cubic smoothstep

```
w(s) = 3s² - 2s³    (s ∈ [0, 1])
```

Properties: `w(0) = 0, w(1) = 1, w'(0) = 0, w'(1) = 0` — zero velocity at both endpoints eliminates sudden acceleration.

### B3 — Phase 1: θ_home → frames[0].angles

```
for i in 0..kInitSteps (1.5s):
    s = i / kInitSteps
    w_pos = CubicSmoothStep(s)
    weight = s * 0.5                    // linear 0→0.5
    θ_out[j] = θ_home[j] + w_pos * (frames[0].angles[j] - θ_home[j])
    PublishCmd(q=θ_out, dq=0, kp=base, kd=base, weight=weight)
```

### B4 — Phase 3: frames.back().angles → θ_home

Normal exit (no safety fault):

```
for i in 0..kExitSteps (1.5s):
    s = i / kExitSteps
    w_pos = CubicSmoothStep(s)
    weight = 1.0 - CubicSmoothStep(s)   // cubic 1→0
    θ_out[j] = frames.back().angles[j] + w_pos * (θ_home[j] - frames.back().angles[j])
    PublishCmd(q=θ_out, dq=0, kp=base, kd=base, weight=weight)
```

0.5s safety-fault exit unchanged from current code (ramp from current_angles, stay there, weight→0 immediately).

### B5 — Home command (standalone, no gesture file)

```
θ_current = read from rt/low_state now
for i in 0..kHomeSteps (1.5s):
    s = i / kHomeSteps
    w_pos = CubicSmoothStep(s)
    weight = 1.0 - CubicSmoothStep(s)   // cubic 1→0
    θ_out[j] = θ_current[j] + w_pos * (θ_home[j] - θ_current[j])
    PublishCmd(q=θ_out, dq=0, kp=base, kd=base, weight=weight)
```

---

## C — Binary Architecture: Daemon Mode

Replace one-shot `gesture_replay <iface> <file.json>` with a long-lived daemon:

```
gesture_replay <iface> --daemon
```

### C1 — Lifecycle

```
1. Connect DDS, init loco_client, ChangeMode(kWalking)
2. UpperBodyCustomControl(true)
3. Subscribe rt/low_state, rt/fall_down
4. Wait for first valid OnLowState → snapshot θ_home
5. Save θ_home to /tmp/gesture_home.bin
6. Print "[READY]\n" to stdout
7. Loop reading stdin commands:
```

### C2 — stdin command protocol

| Command | Action | On success | On failure |
|---------|--------|------------|------------|
| `play <path>` | Phase1→2→3 for gesture file | `[DONE]\n` | `[ERROR] <msg>\n` |
| `home` | Phase for current→θ_home + release grip | `[HOME]\n` | `[ERROR] <msg>\n` |
| `stop` | Release control, exit process | (silent exit 0) | — |
| SIGTERM/SIGINT | Same as stop (safety ramp-out from current position) | — | — |

### C3 — Phase 2 exit check (unchanged)

Safety subscribers (`g_fall_detected`, `g_overheat_detected`) still abort Phase 2. On safety fault: skip converge, ramp-out 0.5s from current_angles (NOT from θ_home — arm is mid-trajectory, moving it toward θ_home from an unpredictable position after a fall could make things worse).

### C4 — Daemon exit

On `stop` or SIGTERM:
1. If mid-playback: same safety ramp-out as current code (0.5s from current_angles)
2. If idle (at θ_home): short 0.3s weight→0, then `UpperBodyCustomControl(false)`
3. ScopeGuard runs, restores original mode

---

## D — Robot prerequisites (unchanged from existing)

- Robot NOT in kDamping mode (abort if so)
- `FASTRTPS_DEFAULT_PROFILES_FILE` must be set
- UpperBodyCustomControl(true) before any arm command
- Weight ramp 0→0.5 before commanding non-zero target

---

## E — Python: GestureRunner lifecycle

### E1 — New methods

```python
class GestureRunner:
    # Replace run(filename) with lifecycle

    async def activate(self):
        spawn: gesture_replay <iface> --daemon
        stream stdout → WebSocket
        wait for "[READY]"
        _status = "idle"

    async def play(self, filename: str):
        send "play {path}\n" to subprocess stdin
        _status = "running"
        stream until "[DONE]" or "[ERROR]"
        _status = "idle"

    async def go_home(self):
        send "home\n" to subprocess stdin
        _status = "going_home"
        stream until "[HOME]" or "[ERROR]"
        _status = "idle"

    async def deactivate(self):
        send "stop\n" to subprocess stdin
        wait for exit
        _status = "not_activated"
```

### E2 — Conflict check

`check_conflict()` unchanged: blocks activate if `booster-gesture-joint.service` is active.

### E3 — Safety monitor

`_watch_safety()` unchanged: polls `FeedbackController.is_safe()` every 0.5s while running/going_home, sends SIGTERM on fault.

### E4 — WebSocket status

```json
{"type": "status", "status": "not_activated|idle|running|going_home|error", "active_file": null}
```

Sent on every state transition and on new WebSocket connect.

---

## F — API Changes (main.py)

| Endpoint | Old | New |
|----------|-----|-----|
| POST `/api/activate` | — (new) | `activate()` |
| POST `/api/run` | `run_gesture(name)` | `play(name)` — only valid when status=idle |
| POST `/api/home` | — (new) | `go_home()` — only valid when status=idle |
| POST `/api/stop` | `stop_gesture()` | unchanged |
| POST `/api/deactivate` | — (new) | `deactivate()` |
| POST `/api/upload` | unchanged | unchanged |
| GET `/api/files` | unchanged | unchanged |
| DELETE `/api/files/{name}` | unchanged | unchanged |
| GET `/api/status` | unchanged (returns dict) | extended with all states |
| WS `/ws` | unchanged | unchanged |

---

## G — Frontend (Svelte)

### G1 — State mapping

| status | Activate btn | Run btn | Home btn | Stop btn |
|--------|-------------|---------|----------|----------|
| not_activated | ENABLED | disabled | disabled | disabled |
| idle | disabled | ENABLED | ENABLED | ENABLED |
| running | disabled | disabled | disabled | ENABLED |
| going_home | disabled | disabled | disabled | ENABLED |
| error | ENABLED (re-activate) | disabled | disabled | ENABLED |

### G2 — Components

`ReplayPanel.svelte` gains Activate and Home buttons. File selection + Run remain as-is but gated on `status === 'idle'`.

### G3 — store.js

Add `status` values: `'not_activated'`, `'going_home'`. No other store changes.

---

## H — Summary of file changes

| File | Change | Scope |
|------|--------|-------|
| `gesture_replay/gesture_replay.cpp` | Daemon mode, OnLowState extended, cubic spline Phase 1/3, home command | Large (core rewrite of main) |
| `gesture_runner.py` | Lifecycle methods (activate/play/home/deactivate), daemon stdin protocol | Large (core rewrite) |
| `main.py` | 3 new endpoints, status validation per state | Medium |
| `frontend/src/store.js` | 2 new status values | Tiny |
| `frontend/src/components/ReplayPanel.svelte` | Activate + Home buttons, per-state gating | Medium |
| `CLAUDE.md` | Update architecture + commands | Small |
| `docs/operation-guide.md` | Update flow with Activate/Home steps | Small |
| `tests/test_gesture_runner.py` | Update for lifecycle API | Medium |

Files NOT changed: `gesture_joint/`, `sim/`, `csv_to_gesture.py`, `demo_joint.py`, `demo_launcher.py`, `frontend/src/components/UploadZone.svelte`, `frontend/src/components/FileList.svelte`, `deploy_gesture_ui.sh`, `booster-gesture-ui.service`.

---

## I — Testing

**C++:** Manual on-robot verification only (consistent with existing convention — no GoogleTest). Verify: (1) daemon starts, prints [READY]; (2) `play` command runs gesture; (3) `home` command returns arm to θ_home; (4) safety flags still abort playback; (5) `stop` exits cleanly with ScopeGuard restoring mode.

**Python:** Update existing `test_gesture_runner.py` (3 tests) for lifecycle API. Add tests for activate→play→home→deactivate flow, state-machine gating (play rejected when not idle, activate rejected when already activated).

**Frontend:** Manual — verify button enable/disable per state via WebSocket status messages.
