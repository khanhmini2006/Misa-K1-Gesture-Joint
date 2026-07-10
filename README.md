# Misa-K1-Gesture-Joint

Gesture replay system for Booster K1 robot upper body (8 arm joints). Upload a gesture JSON file via Web UI → cubic-spline-anchored 50Hz DDS replay with fall/overheat detection.

## Architecture

```
Camera (dev machine) ──► Gesture JSON ──► Web UI upload ──► C++ daemon (robot) ──► DDS rt/joint_ctrl
       or                        or               │                                │
GMR CSV ──► csv_to_gesture.py ──┘   sim preview   │  FastAPI :8081                 │  8 arm motors
                                                   │  stdin protocol                │  safety: fall + 65°C
```

**Two independent data sources → one JSON format → one replay engine:**

| Source | Pipeline | Output |
|--------|----------|--------|
| Live webcam | `demo_joint.py` → MediaPipe → `JointMapper` → `OneEuroFilter` → **Savitzky-Golay** → `recording_export.py` | `gesture_*.json` |
| GMR CSV | `csv_to_gesture.py` → **clip 0.05 rad margin** → (optional) `sim/joint_sim.py --csv` MuJoCo preview | `*.json` |

**Replay engine (C++ daemon):** `gesture_replay <iface>` — long-lived process reading stdin commands. All interpolation uses `CubicSmoothStep(s) = 3s² - 2s³` (zero-velocity endpoints). Angles clipped with 0.05 rad margin from URDF limits to avoid PID saturation.

```
Startup: UpperBodyCustomControl(true) → snapshot θ_home from rt/low_state → save /tmp/gesture_home.bin → print [READY]

play <path.json>:
  Phase 1 (1.5s)   cubic spline current→frames[0],   weight ramp 0→1.0
  Phase 2 (50Hz)   ClampVelocity + AdaptivePD playback
  Phase 3 (1.5s)   cubic spline frames.back()→θ_home, weight=1.0 held, then 0.3s release

home:               cubic spline current→θ_home (1.5s, weight=1.0, 0.3s release)

stop:               ScopeGuard → UpperBodyCustomControl(false) → restore mode
```

**Safety (2-layer defense-in-depth):**

| Layer | Mechanism | Latency |
|-------|-----------|---------|
| Primary (C++) | `rt/fall_down` + `rt/low_state` subscriber, in-process, same 50Hz loop | Immediate |
| Secondary (Python) | `FeedbackController` async poll every 0.5s, sends SIGTERM to subprocess | < 1s |

**Fault handling (differentiated):**

| Fault | Action | Rationale |
|-------|--------|-----------|
| Overheat >= 65°C | kp=0, weight→0 immediately | Release torque to stop heat generation |
| Fall detected | Hold current position, weight→0 over 0.5s | Prevent arm from hitting robot/ground |
| Stop requested | Hold current position, weight→0 over 0.5s | Controlled stop |

## Project Structure

```
gesture_replay/           C++ daemon binary (build & run ON robot aarch64)
  gesture_replay.cpp      Daemon: stdin protocol, cubic spline, safety subscribers
  CMakeLists.txt

gesture_joint/            Python pipeline (dev machine, needs GPU/webcam)
  joint_mapper.py         Geometric arm pose from MediaPipe landmarks
  pose_estimator.py       Async MediaPipe LIVE_STREAM
  feedback_controller.py  Safety monitor (EMA-smoothed state estimation)
  smoother.py             OneEuroFilter per-joint noise filter
  recording_export.py     angles_to_frame → frames_to_recording
  configs/                joint_limits.yaml, mapper_params.yaml

frontend/                 Svelte 4 + Vite 5 Web UI
  src/
    App.svelte            WebSocket message routing
    store.js              Reactive state (files, status, logs, joints)
    components/
      UploadZone.svelte   Drag-drop JSON upload
      FileList.svelte     File browser (list/select/delete)
      ReplayPanel.svelte  Activate/Run/Home/Deactivate buttons + live log

sim/                      MuJoCo simulation (dev machine)
  joint_sim.py            Preview JSON or CSV trajectory in MuJoCo viewer

main.py                   FastAPI server (port 8081)
gesture_runner.py         Daemon lifecycle: activate/play/home/deactivate
csv_to_gesture.py         Convert GMR CSV → gesture JSON
demo_joint.py             Live gesture capture demo (webcam)
demo_launcher.py          Menu to pick webcam/video source → launch demo

tests/                    pytest (61 tests, run from repo root)
docs/                     Specs, plans, operation guide, troubleshooting
static/                   Built frontend (output of npm run build)
recordings/               Gesture JSON files (gitignored)
```

## Web UI State Machine

```
not_activated ──[⚡ Activate]──► activating ──[READY]──► idle
    ▲                               │               ╱        ╲
    │                               │         [▶ Run]      [♲ Home]
    │                        [⏻ Deactivate]      ▼              ▼
    │                               │         running      going_home
    └───────────────────────────────┘           │              │
                                     [DONE] or [HOME] ──────┘
```

## Quick Start

### Dev machine (code + test)

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
pip install -r requirements.txt
pytest tests/ -v                         # 61 tests

# Frontend dev
cd frontend && npm install && npm run dev  # → localhost:5173 with API proxy

# MuJoCo preview (no robot needed)
python sim/joint_sim.py --csv path/to/arms.csv
```

### Deploy to robot

```bash
bash deploy_gesture_ui.sh
# → http://misa-k1.local:8081
```

### Robot manual usage (SSH)

```bash
ssh booster@misa-k1.local
cd /home/booster/tdkhanh/gesture_replay/build
export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
./gesture_replay 127.0.0.1
# Wait for [READY], then type commands:
#   play /home/booster/tdkhanh/gesture_json/arms.json
#   home
#   stop
```

## Recording Format

```json
{
  "metadata": {"fps": 10, "frame_count": 50, "duration_s": 5.0, "created_at": "..."},
  "frames": [
    {"t": 0.0, "angles": {
      "l_shoulder_pitch": 0.0, "l_shoulder_roll": 0.0,
      "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
      "r_shoulder_pitch": 0.0, "r_shoulder_roll": 0.0,
      "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0
    }}
  ]
}
```

## API Endpoints

| Method | Endpoint | State gate | Description |
|--------|----------|------------|-------------|
| POST | `/api/activate` | not_activated | Spawn daemon, wait for [READY] |
| POST | `/api/run/{name}` | idle | Play gesture file |
| POST | `/api/home` | idle | Return arm to θ_home |
| POST | `/api/stop` | running, going_home | SIGTERM daemon (safety ramp-out) |
| POST | `/api/deactivate` | idle, error | Clean shutdown, release arm |
| POST | `/api/upload` | any | Upload JSON file |
| GET | `/api/files` | any | List gesture files |
| DELETE | `/api/files/{name}` | any | Delete gesture file |
| GET | `/api/status` | any | `{status, active_file, conflict}` |
| WS | `/ws` | any | Real-time log + status broadcast |

## Robot Prerequisites

- Firmware >= v1.4
- Robot in `kWalking` mode (NOT `kDamping`)
- `FASTRTPS_DEFAULT_PROFILES_FILE` set before SDK init
- Arm at safe starting position before Activate
- No `booster-gesture-joint.service` running (automatic conflict check)

## Safety Limits

| Joint | Velocity (rad/s) | Limit range (rad) |
|-------|-----------------|--------------------|
| Shoulder pitch | 1.5 | -3.32 to +1.22 |
| Shoulder roll | 1.5 | -1.74 to +1.57 |
| Elbow pitch | 2.0 | -2.27 to +2.27 |
| Elbow yaw | 2.0 | -2.44 to +0.00 (left), 0.00 to +2.44 (right) |
| Temperature | — | Stop at 65°C |

See `gesture_joint/configs/joint_limits.yaml` and `rules/gesture-safety.md` for full details.
