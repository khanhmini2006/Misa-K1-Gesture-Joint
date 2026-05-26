# Gesture Export & Web Playback — Design Spec

**Date:** 2026-05-26  
**Repos:** Misa-K1-Gesture-Joint, Misa-Booster-Webservice  
**Status:** Approved

---

## Overview

Add record/export to `demo_launcher.py` so users can save a gesture session as a JSON file on their PC, then upload and play it back on the robot via the Web UI.

---

## Architecture

```
[Máy PC]                              [Robot misa-k1.local]
  │                                         │
  ├─ demo_launcher.py                       ├─ gesture-container:8090
  │    [R] toggle record                    │    POST /recordings/upload
  │    [E] export → .json (local)           │    POST /recordings/{name}/play
  │                                         │    DELETE /recordings/{name}
  └─ Browser → misa-k1.local:8080 ─────────┴─ Web UI (Svelte)
                   Tab "Recordings"              upload + list + play
```

---

## JSON Format

Standard format shared between `demo_launcher.py` export and `controller_server.py` playback:

```json
{
  "metadata": {
    "fps": 10,
    "frame_count": 120,
    "duration_s": 12.0,
    "created_at": "2026-05-26T14:30:00"
  },
  "frames": [
    {
      "t": 0.0,
      "angles": {
        "l_shoulder_pitch": 0.3,
        "l_shoulder_roll": -0.1,
        "l_elbow_pitch": 0.5,
        "l_elbow_yaw": 0.0,
        "r_shoulder_pitch": 0.3,
        "r_shoulder_roll": 0.1,
        "r_elbow_pitch": 0.5,
        "r_elbow_yaw": 0.0
      }
    }
  ]
}
```

This format already exists in `gesture-container/controller_server.py` — no new format invented.

---

## Changes: Misa-K1-Gesture-Joint

### `demo_launcher.py`

**New keys in `run_demo()`:**
- `R` — toggle recording. When ON, append `{t_rel, angles}` to buffer each frame. Show `● REC` overlay (red, top-right).
- `E` — stop recording if active, serialize buffer to JSON, save to same directory as source video or `~/Desktop/` for webcam. Filename: `gesture_YYYYMMDD_HHMMSS.json`. Print saved path to terminal.

**Implementation notes:**
- Tap into `commanded` JointAngles already computed in the render loop — no pipeline changes
- Buffer is a `list[dict]`, cleared on `R` press (start new recording)
- FPS derived from actual frame timestamps, not assumed constant
- `E` works even if not currently recording — exports whatever is in buffer

**No changes to:**
- `joint_mapper.py`, `arm_controller.py`, `feedback_controller.py`
- `one_euro_filter.py`, `pose_estimator.py`
- Any config files

---

## Changes: Misa-Booster-Webservice

### `gesture-container/controller_server.py`

**New endpoints:**

```
POST /recordings/upload
  body: multipart/form-data, field "file" (.json)
  validation: must have "metadata" and "frames" keys
  saves to: /app/recordings/{original_filename}
  returns: {"name": str, "frame_count": int, "duration_s": float}

DELETE /recordings/{name}
  deletes: /app/recordings/{name}.json
  returns: {"ok": true}
```

**Existing endpoints reused as-is:**
- `GET /recordings` — list all
- `POST /recordings/{name}/play` — execute on robot

### `frontend/src/` — Recordings panel

Added inside the existing Gesture tab (or as a sub-section):

- **Upload area**: drag-drop or `<input accept=".json">` → POST to `/recordings/upload`
- **Recording list**: name, duration, frame count, created date
- **▶ Play** button → `POST /recordings/{name}/play`, shows `playing...` badge until done
- **✕ Delete** button → `DELETE /recordings/{name}`, removes from list
- **Status badge**: `idle` / `playing...` / `done` / `error`

---

## Data Flow

```
demo_launcher.py
  └─ [R] start → buffer = []
  └─ each frame → buffer.append({t, angles})
  └─ [E] → json.dumps(buffer) → write gesture_YYYYMMDD.json

Browser (PC)
  └─ open misa-k1.local:8080
  └─ Recordings tab → pick file → POST /recordings/upload

gesture-container (robot)
  └─ save to /app/recordings/
  └─ [Play] → read frames → JointController.send() per frame with timing
```

---

## Out of Scope

- Web-based preview / MuJoCo in browser
- RL/BeyondMimic NPZ pipeline
- joint_limits.yaml changes
- HTTP push from demo_launcher (user uploads manually via browser)
