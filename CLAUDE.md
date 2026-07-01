# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo does

Gesture imitation + replay system for Booster K1 robot upper body.

Two distinct layers:
1. **Python pipeline** (`gesture_joint/`) — MediaPipe pose estimation → geometric joint mapping → recording export → FastAPI web UI
2. **C++ binary** (`gesture_replay/`) — safety-critical 50Hz DDS replay onto `rt/joint_ctrl`; must run on robot (aarch64)

Joint coverage: 8 arm joints in C++ replay (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw ×2). Head joints exist in `joint_limits.yaml` config but are not yet in the C++ binary.

## Commands

### Python setup
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
pip install -r requirements.txt
```

### Python tests
```bash
pytest tests/                        # all tests
pytest tests/test_joint_mapper.py    # single file
pytest tests/test_joint_mapper.py::test_arms_down_gives_home_roll  # single test
pytest --cov=gesture_joint --cov-report=term-missing  # with coverage
```
No `pytest.ini`/`pyproject.toml` — pytest runs with defaults, tests import `gesture_joint` directly (run from repo root).

### Run FastAPI server (dev machine)
```bash
python main.py          # http://localhost:8081
```

### Live gesture demos (dev machine, needs webcam/GPU)
```bash
python demo_joint.py      # camera feed + MuJoCo viewer, fixed webcam source, Q to quit
python demo_launcher.py   # menu to pick source first (webcam / video file / playback speed), then launches same pipeline
```
Both use `JointMapper` (geometric), not `IKJointMapper` — see Architecture note below.

### Frontend (Svelte 4 + Vite 5)
```bash
cd frontend
npm install
npm run dev             # dev server with API proxy → localhost:8081
npm run build           # outputs to ../static/
```

### Run MuJoCo sim
```bash
python sim/joint_sim.py --demo
python sim/joint_sim.py --input video.mp4
# Requires: ../../booster_assets/robots/K1/K1_22dof.xml
```

### Preview / convert pre-computed joint-angle CSV (e.g. GMR retargeting output)
```bash
# Preview in MuJoCo before trusting the trajectory
python sim/joint_sim.py --csv path/to/arms.csv

# Export to gesture JSON for real-robot replay (existing upload/replay path, unchanged)
python csv_to_gesture.py --input path/to/arms.csv --output recordings/arms.json
```
CSV needs a header row with these columns (order-independent, extra columns ignored): `t, l_shoulder_pitch, l_shoulder_roll, l_elbow_pitch, l_elbow_yaw, r_shoulder_pitch, r_shoulder_roll, r_elbow_pitch, r_elbow_yaw`. Values are clipped to `urdf_min`/`urdf_max` from `joint_limits.yaml` (looser than `safe_min`/`safe_max`, which exist to tame live MediaPipe jitter and would needlessly distort an already-smooth offline trajectory). Note: `gesture_replay.cpp`'s own `kArmLimits` are a separately hardcoded array not currently synced to `joint_limits.yaml` — it reclamps independently at load time, so a trajectory previewed clean in MuJoCo isn't guaranteed byte-for-byte identical to what plays on the real robot for every joint. See `gesture_joint/csv_loader.py` and `docs/superpowers/specs/2026-07-01-csv-arm-input-design.md`.

### Build C++ binary (must run ON robot)
```bash
ssh booster@misa-k1.local
cd /home/booster/gesture_replay && mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)
```

### Deploy everything to robot
```bash
bash deploy_gesture_ui.sh
# 5 phases: (1) npm build → (2) rsync main.py + gesture_runner.py + static/ → (3) rsync C++ source →
# (4) cmake + make on robot → (5) pip install deps + systemctl restart booster-gesture-ui
# Opens http://misa-k1.local:8081 when done
```
Requires `sshpass` on the dev machine (script hardcodes robot password `123456` — OK on isolated robot LAN). C++ binary links statically to `libbooster_robotics_sdk`, dynamically to `fastrtps`/`fastcdr`.

### Service management (on robot)
```bash
ssh booster@misa-k1.local
sudo systemctl status booster-gesture-ui   # check if running
sudo systemctl restart booster-gesture-ui  # restart after deploy
journalctl -u booster-gesture-ui -f        # tail logs
```
Service definition in `booster-gesture-ui.service` — runs as user `booster`, sources ROS2 setup.bash before launching `main.py`.

## Architecture

### Python pipeline (`gesture_joint/`)

```
Camera → AsyncPoseEstimator (MediaPipe LIVE_STREAM)
       → TemporalLandmarkSmoother (EMA, heavier smoothing on Z/depth than X/Y)
       → JointMapper (geometric decomposition → 8 joint angles)
       → OneEuroFilter / MultiJointFilter (per-joint noise filter)
       → FeedbackController (safety monitor: temp, torque, fall)
       → JointController → SDK ArmController (dry_run=True on dev)
       → recording_export → JSON gesture file
```

**Two joint mapper implementations exist — only one is actually wired in:**
- `joint_mapper.py` (`JointMapper`) — geometric atan2 decomposition. This is what every real entry point uses: `demo_joint.py`, `demo_launcher.py`, `sim/joint_sim.py`, and all tests.
- `ik_joint_mapper.py` (`IKJointMapper`) — ikpy-based IK solver for shoulder joints, elbow still geometric. Exported from `gesture_joint/__init__.py` and described there as the pipeline default, but **no script actually imports or runs it**. Treat `__init__.py`'s docstring pipeline description as aspirational, not current behavior.

Configs live in `gesture_joint/configs/`:
- `joint_limits.yaml` — safe/urdf limits, SDK indices, control Hz, tracking params
- `mapper_params.yaml` — EMA alpha, elbow gains, body frame params

### C++ replay (`gesture_replay/gesture_replay.cpp`)

Single binary, 3 phases:
1. **Ramp in** (1.5s): weight 0→0.5, hold first frame
2. **Playback** (50Hz): linear interpolation between frames + feedforward velocity computed from the *clamped* delta (not raw frame velocity), so dq_ff matches what's actually commanded
3. **Ramp out** (2s normal, 0.5s on SIGINT): weight→0

RAII `ScopeGuard` always calls `UpperBodyCustomControl(false)` and restores original robot mode on exit/signal.

Velocity-adaptive PD: Kp decreases (60→8), Kd increases (5→30) at high velocity — arm becomes more compliant but more damped.

Per-step velocity clamp (`ClampVelocity`): shoulder 1.5 rad/s, elbow 2.0 rad/s (per `gesture-safety.md`). Tracks current commanded position, clamps delta each 20ms step before publish.

`PublishCmd`/`PublishCmdAdaptive` return `pub->Write()`'s bool result. Playback loop counts consecutive write failures and aborts after 5 in a row (DDS connection presumed dead) rather than silently spinning.

### FastAPI server (`main.py` + `gesture_runner.py`)

- `GestureRunner` spawns one `gesture_replay` subprocess, manages lifecycle
- Conflict check: blocks replay if `booster-gesture-joint.service` (Python gesture pipeline) is active via `systemctl is-active`
- Binary waits on stdin for "Press ENTER to start playback" after Phase 1 (~3s) — `GestureRunner._auto_enter()` writes `\n` to the subprocess after a fixed 4s delay so the Web UI flow needs no manual confirmation
- `GESTURE_DIR` env var overrides default `/home/booster/gesture_json`
- Serves built frontend from `static/` via `StaticFiles` mount

**WebSocket `/ws`** — JSON messages broadcast to all connected UIs:
| type | payload | when |
|------|---------|------|
| `status` | `{status, active_file, conflict}` | on connect + every status change |
| `log` | `{text}` | each stdout line from C++ subprocess |
| `error` | `{text}` | subprocess exits non-zero or exception |
| `joints` | `{t, L_ShP, L_ShR, ...}` | ~10Hz during replay (disabled by default, needs `ENABLE_JOINT_SUBSCRIBER=1` — SDK pybind11 subscriber crashes with SIGABRT on GC after replay ends otherwise) |

**Systemd service** (`booster-gesture-ui.service`): runs `main.py` as user `booster` on robot, auto-restarts after 5s. Sources ROS2 setup.bash before launch.

### Frontend (`frontend/src/`)

Svelte 4, single `App.svelte` composing 3 components: `UploadZone` (drag-drop JSON upload), `FileList` (list/select/delete recordings), `ReplayPanel` (Run/Stop + live log + elapsed progress). Shared reactive state in `store.js` (files, status, activeFile, logs, joints, elapsed/duration derived progress). WebSocket message handling lives in `App.svelte`'s `onmessage`, not in the store.

### Recording format (JSON)

```json
{
  "metadata": {"fps": 10, "frame_count": 50, "duration_s": 5.0, "created_at": "..."},
  "frames": [{"t": 0.0, "angles": {"l_shoulder_pitch": 0.0, ...}}, ...]
}
```
8 joints per frame: `l/r_shoulder_pitch`, `l/r_shoulder_roll`, `l/r_elbow_pitch`, `l/r_elbow_yaw`.

Generated by `gesture_joint/recording_export.py` (`angles_to_frame` + `frames_to_recording`).

## Critical SDK quirks (verified on real K1)

**SDK ArmJoint enum naming bug** — enum names are swapped vs URDF:
- `kLeftYaw=4` → actually controls `Left_Elbow_Pitch` (forearm twist/swivel)
- `kLeftElbow=5` → actually controls `Left_Elbow_Yaw` (hinge/bend)
- Same swap for right arm (indices 8, 9)

**MediaPipe world frame** (verified from real K1 camera):
- X+: person's LEFT, Y+: DOWN, Z+: toward camera

**Robot prerequisites for C++ replay:**
- Robot must NOT be in `kDamping` mode — switch to `kWalking` first
- Must set `FASTRTPS_DEFAULT_PROFILES_FILE` before SDK init
- Must ramp weight 0→0.5 before sending target positions

**Do not use ArmController from Python** for real-time gesture — firmware already runs PD at 100Hz internally (kp=60, kd=3). Sending PD-corrected commands on top causes double-PD instability.

## Safe limits

Hard limits in `gesture_joint/configs/joint_limits.yaml` (safe_min/safe_max are tighter than URDF limits). C++ binary enforces `kArmLimits` via `std::clamp` on every frame load. **Never widen safe limits without updating both files.**

Head joints: pitch [-0.349, +0.500], yaw [-0.785, +0.785].
