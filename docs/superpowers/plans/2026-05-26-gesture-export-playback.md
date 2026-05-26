# Gesture Export & Web Playback — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add R/E record-export to `demo_launcher.py` and a JSON upload+play panel in the Web UI so users can preview gestures locally then execute them on the robot.

**Architecture:** `demo_launcher.py` records `commanded` JointAngles to a local JSON file. User uploads the file via browser to `misa-k1.local:8080`. The FastAPI proxy forwards to `gesture-container:8090/recordings/upload`, which saves it. The existing `/recordings/{name}/play` endpoint executes it on the robot.

**Tech Stack:** Python (OpenCV, json, datetime), FastAPI (UploadFile), Svelte, httpx

---

## File Map

| File | Action | What changes |
|------|--------|--------------|
| `demo_launcher.py` | Modify | Add R/E keys, record buffer, JSON export |
| `gesture-container/controller_server.py` | Modify | Add `POST /recordings/upload` endpoint |
| `server/routers/gesture.py` | Modify | Add dedicated multipart-safe `/api/gesture/recordings/upload` route |
| `frontend/src/stores/gesture.js` | Modify | Add `uploadJsonRecording(file)` function |
| `frontend/src/components/GesturePanel.svelte` | Modify | Add JSON upload section inside recordings panel |
| `tests/test_gesture_export.py` | Create | Unit tests for JSON serialization helper |
| `tests/test_recordings_upload.py` | Create | FastAPI TestClient tests for upload endpoint |

---

## Task 1 — JSON serialization helper + tests (demo_launcher side)

The record/export logic in `demo_launcher.py` needs a pure serialization function that can be tested without OpenCV.

**Files:**
- Create: `gesture_joint/recording_export.py`
- Create: `tests/test_gesture_export.py`

- [ ] **Step 1: Write failing tests**

```python
# tests/test_gesture_export.py
import json, pytest
from gesture_joint.recording_export import frames_to_recording, angles_to_frame
from gesture_joint.joint_mapper import JointAngles

def _angles():
    return JointAngles(
        valid=True,
        l_shoulder_pitch=0.3, l_shoulder_roll=-0.1,
        l_elbow_pitch=0.5,    l_elbow_yaw=0.0,
        r_shoulder_pitch=0.3, r_shoulder_roll=0.1,
        r_elbow_pitch=0.5,    r_elbow_yaw=0.0,
    )

def test_angles_to_frame_fields():
    f = angles_to_frame(t=0.5, angles=_angles())
    assert f["t"] == pytest.approx(0.5)
    assert set(f["angles"].keys()) == {
        "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
        "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
    }

def test_frames_to_recording_metadata():
    frames = [angles_to_frame(i * 0.1, _angles()) for i in range(30)]
    rec = frames_to_recording(frames)
    assert rec["metadata"]["frame_count"] == 30
    assert rec["metadata"]["duration_s"] == pytest.approx(2.9, abs=0.01)
    assert "fps" in rec["metadata"]
    assert "created_at" in rec["metadata"]
    assert len(rec["frames"]) == 30

def test_frames_to_recording_empty():
    rec = frames_to_recording([])
    assert rec["metadata"]["frame_count"] == 0
    assert rec["metadata"]["duration_s"] == 0.0

def test_json_roundtrip():
    frames = [angles_to_frame(i * 0.1, _angles()) for i in range(5)]
    rec = frames_to_recording(frames)
    dumped = json.dumps(rec)
    loaded = json.loads(dumped)
    assert loaded["frames"][0]["angles"]["l_shoulder_pitch"] == pytest.approx(0.3)
```

- [ ] **Step 2: Run tests — expect FAIL (module not found)**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python -m pytest tests/test_gesture_export.py -v 2>&1 | head -20
```

Expected: `ModuleNotFoundError: No module named 'gesture_joint.recording_export'`

- [ ] **Step 3: Create `gesture_joint/recording_export.py`**

```python
"""Serialize JointAngles recording buffer to JSON-compatible dict."""
from __future__ import annotations
from datetime import datetime
from gesture_joint.joint_mapper import JointAngles


def angles_to_frame(t: float, angles: JointAngles) -> dict:
    return {
        "t": round(t, 4),
        "angles": {
            "l_shoulder_pitch": round(angles.l_shoulder_pitch, 4),
            "l_shoulder_roll":  round(angles.l_shoulder_roll,  4),
            "l_elbow_pitch":    round(angles.l_elbow_pitch,    4),
            "l_elbow_yaw":      round(angles.l_elbow_yaw,      4),
            "r_shoulder_pitch": round(angles.r_shoulder_pitch, 4),
            "r_shoulder_roll":  round(angles.r_shoulder_roll,  4),
            "r_elbow_pitch":    round(angles.r_elbow_pitch,    4),
            "r_elbow_yaw":      round(angles.r_elbow_yaw,      4),
        },
    }


def frames_to_recording(frames: list[dict]) -> dict:
    n = len(frames)
    duration = round(frames[-1]["t"], 4) if n > 0 else 0.0
    fps = round(n / duration, 1) if duration > 0 else 0.0
    return {
        "metadata": {
            "fps": fps,
            "frame_count": n,
            "duration_s": duration,
            "created_at": datetime.now().isoformat(timespec="seconds"),
        },
        "frames": frames,
    }
```

- [ ] **Step 4: Run tests — expect PASS**

```bash
python -m pytest tests/test_gesture_export.py -v
```

Expected: `4 passed`

- [ ] **Step 5: Commit**

```bash
git add gesture_joint/recording_export.py tests/test_gesture_export.py
git commit -m "feat: add recording_export helper + tests"
```

---

## Task 2 — Add R/E keys to demo_launcher.py

**Files:**
- Modify: `demo_launcher.py`

- [ ] **Step 1: Locate the key-handling block in `run_demo()`**

Open `demo_launcher.py`. Find the section inside the `for frame_obj in src:` loop that handles `cv2.waitKey`. It currently looks like:

```python
key = cv2.waitKey(1) & 0xFF
if key == ord('q'):
    break
if key == ord('b'):
    reselect = True
    break
```

- [ ] **Step 2: Add record state variables before the loop**

Find the line `fps_times = []; det_ok = 0; det_total = 0; ts = 0` and add after it:

```python
_rec_buffer: list[dict] = []
_rec_active: bool = False
_rec_start: float = 0.0
```

- [ ] **Step 3: Add frame buffering inside the render loop**

Find the line `ctrl.send(commanded)` (or `ctrl.send(JointAngles(valid=True))`). Directly after the full `if fault == FAULT_NONE: ... else: ...` block, add:

```python
            if _rec_active and commanded.valid:
                from gesture_joint.recording_export import angles_to_frame
                _rec_buffer.append(
                    angles_to_frame(time.monotonic() - _rec_start, commanded)
                )
```

- [ ] **Step 4: Add R key handler — toggle recording**

Inside the `key = cv2.waitKey(1)` block, after the existing key handlers, add:

```python
            if key == ord('r'):
                if not _rec_active:
                    _rec_buffer = []
                    _rec_start = time.monotonic()
                    _rec_active = True
                    print("[REC] Recording started")
                else:
                    _rec_active = False
                    print(f"[REC] Recording stopped — {len(_rec_buffer)} frames buffered")
```

- [ ] **Step 5: Add E key handler — export JSON**

After the R key block, add:

```python
            if key == ord('e'):
                _rec_active = False
                if not _rec_buffer:
                    print("[EXPORT] Buffer is empty — press R first to record")
                else:
                    from gesture_joint.recording_export import frames_to_recording
                    import json
                    from datetime import datetime
                    rec = frames_to_recording(_rec_buffer)
                    ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
                    if source == "webcam":
                        out_dir = os.path.expanduser("~/Desktop")
                    else:
                        out_dir = os.path.dirname(os.path.abspath(source))
                    out_path = os.path.join(out_dir, f"gesture_{ts_str}.json")
                    with open(out_path, "w") as f:
                        json.dump(rec, f, ensure_ascii=False)
                    print(f"[EXPORT] Saved {len(_rec_buffer)} frames → {out_path}")
                    _rec_buffer = []
```

- [ ] **Step 6: Add REC overlay to the OpenCV frame**

Find the block that draws overlays on `vis` (the OpenCV display frame). After existing overlays, add:

```python
            if _rec_active:
                cv2.putText(vis, "● REC", (vis.shape[1] - 90, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 220), 2)
```

- [ ] **Step 7: Manual smoke test**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python demo_launcher.py
```

- Select webcam or any video
- Press `R` → terminal shows `[REC] Recording started`, red `● REC` appears top-right
- Wait 3-5 seconds
- Press `E` → terminal shows `[EXPORT] Saved N frames → ~/Desktop/gesture_YYYYMMDD_HHMMSS.json`
- Verify file exists: `ls ~/Desktop/gesture_*.json`
- `python -c "import json; d=json.load(open('$(ls ~/Desktop/gesture_*.json | tail -1)')); print(d['metadata'])"`

- [ ] **Step 8: Commit**

```bash
git add demo_launcher.py
git commit -m "feat: add R/E record-export keys to demo_launcher"
```

---

## Task 3 — Add upload endpoint to gesture-container

**Files:**
- Modify: `gesture-container/controller_server.py`
- Create: `tests/test_recordings_upload.py`

Note: `DELETE /recordings/{name}` **already exists** in `controller_server.py` — do not re-add it.

- [ ] **Step 1: Write failing test**

```python
# tests/test_recordings_upload.py
import json, pytest
from pathlib import Path
from fastapi.testclient import TestClient

import sys
sys.path.insert(0, str(Path(__file__).parent.parent / "gesture-container"))

from controller_server import app, RECORDINGS_DIR

client = TestClient(app)

VALID_RECORDING = {
    "metadata": {"fps": 10.0, "frame_count": 2, "duration_s": 0.1, "created_at": "2026-05-26T10:00:00"},
    "frames": [
        {"t": 0.0, "angles": {"l_shoulder_pitch": 0.1, "l_shoulder_roll": 0.0,
                               "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
                               "r_shoulder_pitch": 0.1, "r_shoulder_roll": 0.0,
                               "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0}},
        {"t": 0.1, "angles": {"l_shoulder_pitch": 0.2, "l_shoulder_roll": 0.0,
                               "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
                               "r_shoulder_pitch": 0.2, "r_shoulder_roll": 0.0,
                               "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0}},
    ],
}

def test_upload_valid_json(tmp_path, monkeypatch):
    monkeypatch.setattr("controller_server.RECORDINGS_DIR", tmp_path)
    content = json.dumps(VALID_RECORDING).encode()
    resp = client.post(
        "/recordings/upload",
        files={"file": ("test_gesture.json", content, "application/json")},
    )
    assert resp.status_code == 200
    body = resp.json()
    assert body["name"] == "test_gesture"
    assert body["frame_count"] == 2
    assert (tmp_path / "test_gesture.json").exists()

def test_upload_missing_frames_key(tmp_path, monkeypatch):
    monkeypatch.setattr("controller_server.RECORDINGS_DIR", tmp_path)
    content = json.dumps({"metadata": {}}).encode()
    resp = client.post(
        "/recordings/upload",
        files={"file": ("bad.json", content, "application/json")},
    )
    assert resp.status_code == 422

def test_upload_non_json_extension(tmp_path, monkeypatch):
    monkeypatch.setattr("controller_server.RECORDINGS_DIR", tmp_path)
    resp = client.post(
        "/recordings/upload",
        files={"file": ("recording.txt", b"{}", "text/plain")},
    )
    assert resp.status_code == 400
```

- [ ] **Step 2: Run tests — expect FAIL**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-Booster-Webservice
python -m pytest tests/test_recordings_upload.py -v 2>&1 | head -20
```

Expected: `404 Not Found` on the upload endpoint (route doesn't exist yet).

- [ ] **Step 3: Add upload endpoint to `controller_server.py`**

Find the `@app.get("/recordings")` route. Add the following **before** it:

```python
@app.post("/recordings/upload")
async def upload_recording(file: UploadFile = File(...)):
    from fastapi import UploadFile, File
    if not file.filename.endswith(".json"):
        raise HTTPException(400, "Only .json files accepted")
    content = await file.read()
    try:
        data = json.loads(content)
    except json.JSONDecodeError:
        raise HTTPException(422, "Invalid JSON")
    if "metadata" not in data or "frames" not in data:
        raise HTTPException(422, "Missing 'metadata' or 'frames' keys")
    name = Path(file.filename).stem
    path = RECORDINGS_DIR / f"{name}.json"
    path.write_bytes(content)
    return {
        "name": name,
        "frame_count": len(data["frames"]),
        "duration_s": data["metadata"].get("duration_s", 0.0),
    }
```

Also add `from fastapi import UploadFile, File` to the existing imports at the top of the file if not already present. Check line 1-15 — `UploadFile` and `File` may already be imported; add only what's missing.

- [ ] **Step 4: Run tests — expect PASS**

```bash
python -m pytest tests/test_recordings_upload.py -v
```

Expected: `3 passed`

- [ ] **Step 5: Commit**

```bash
git add gesture-container/controller_server.py tests/test_recordings_upload.py
git commit -m "feat: add POST /recordings/upload endpoint"
```

---

## Task 4 — Multipart-safe proxy route in gesture.py

The existing generic proxy in `server/routers/gesture.py` uses `await request.body()` which does not forward multipart correctly. Add a dedicated route for JSON recording upload.

**Files:**
- Modify: `server/routers/gesture.py`

- [ ] **Step 1: Add the dedicated upload route**

In `server/routers/gesture.py`, find the `@router.post("/api/gesture/upload")` route (video upload). Add the following **after** it:

```python
@router.post("/api/gesture/recordings/upload")
async def upload_recording_json(file: UploadFile = File(...)):
    """Forward JSON recording file to gesture-container — multipart-safe."""
    if not file.filename.endswith(".json"):
        raise HTTPException(400, "Only .json files accepted")
    content = await file.read()
    try:
        resp = await _http.post(
            f"{CONTAINER_URL}/recordings/upload",
            files={"file": (file.filename, content, "application/json")},
        )
        return JSONResponse(status_code=resp.status_code, content=resp.json())
    except httpx.ConnectError:
        raise HTTPException(503, "Gesture container offline")
```

- [ ] **Step 2: Verify the generic proxy still handles DELETE correctly**

The existing `@router.api_route("/api/gesture/{path:path}")` already handles `DELETE /api/gesture/recordings/{name}`. Confirm it still works by checking that the route order means the new `POST /api/gesture/recordings/upload` is matched before the generic catch-all (FastAPI matches routes in definition order — specific routes defined earlier take priority).

The new route is defined before `@router.api_route("/api/gesture/{path:path}")`, so this is correct.

- [ ] **Step 3: Commit**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-Booster-Webservice
git add server/routers/gesture.py
git commit -m "feat: add multipart-safe /api/gesture/recordings/upload proxy route"
```

---

## Task 5 — Frontend: store function + UI

**Files:**
- Modify: `frontend/src/stores/gesture.js`
- Modify: `frontend/src/components/GesturePanel.svelte`

- [ ] **Step 1: Add `uploadJsonRecording` to `gesture.js`**

Open `frontend/src/stores/gesture.js`. After the `uploadVideo` function at the bottom, add:

```javascript
export async function uploadJsonRecording(file) {
  const fd = new FormData();
  fd.append('file', file);
  const res = await fetch('/api/gesture/recordings/upload', { method: 'POST', body: fd });
  if (!res.ok) throw new Error('Upload failed');
  await fetchRecordings();
  return res.json();
}
```

- [ ] **Step 2: Import `uploadJsonRecording` in GesturePanel.svelte**

Open `frontend/src/components/GesturePanel.svelte`. Find the import line:

```javascript
import {
  gestureStatus, recordings, dockerOnline, isActive,
  startPolling, stopPolling, fetchRecordings,
  ...
  playRecording, deleteRecording, uploadVideo,
} from '../stores/gesture.js'
```

Add `uploadJsonRecording` to the import list.

- [ ] **Step 3: Add upload state variables**

In the `<script>` section of `GesturePanel.svelte`, after `let uploadedFilename = null;`, add:

```javascript
let jsonUploadFile = null;
let jsonUploadStatus = ''; // '', 'uploading', 'done', 'error'
let jsonUploadError = '';

async function handleJsonUpload(e) {
  const file = e.target.files[0];
  if (!file) return;
  jsonUploadStatus = 'uploading';
  jsonUploadError = '';
  try {
    await uploadJsonRecording(file);
    jsonUploadStatus = 'done';
    jsonUploadFile = file.name;
  } catch (err) {
    jsonUploadStatus = 'error';
    jsonUploadError = err.message;
  }
}
```

- [ ] **Step 4: Add JSON upload + recordings UI section**

In `GesturePanel.svelte`, find the section that renders the recordings list (look for `{#each $recordings as rec}`). Add the following **above** that `{#each}` block:

```svelte
<!-- JSON Recording Upload -->
<div class="section-header">Chạy file gesture trên robot</div>
<div class="upload-json-area">
  <label class="upload-btn">
    📂 Chọn file .json
    <input type="file" accept=".json" on:change={handleJsonUpload} style="display:none" />
  </label>
  {#if jsonUploadStatus === 'uploading'}
    <span class="badge badge-warn">Đang upload...</span>
  {:else if jsonUploadStatus === 'done'}
    <span class="badge badge-ok">✓ {jsonUploadFile} đã upload</span>
  {:else if jsonUploadStatus === 'error'}
    <span class="badge badge-err">Lỗi: {jsonUploadError}</span>
  {/if}
</div>
```

- [ ] **Step 5: Add CSS for the new elements**

In the `<style>` section of `GesturePanel.svelte`, add:

```css
.upload-json-area {
  display: flex;
  align-items: center;
  gap: 0.5rem;
  margin: 0.5rem 0 1rem;
}
.upload-btn {
  cursor: pointer;
  padding: 0.4rem 0.8rem;
  background: var(--surface2, #2a2a2a);
  border: 1px solid var(--border, #444);
  border-radius: 6px;
  font-size: 0.85rem;
  color: var(--text, #eee);
}
.upload-btn:hover { background: var(--surface3, #333); }
.badge { font-size: 0.78rem; padding: 0.2rem 0.5rem; border-radius: 4px; }
.badge-ok  { background: #1a3a1a; color: #6f6; }
.badge-warn { background: #3a3a1a; color: #ff6; }
.badge-err  { background: #3a1a1a; color: #f66; }
```

- [ ] **Step 6: Build frontend and verify**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-Booster-Webservice/frontend
npm run build
```

Expected: Build completes with no errors.

- [ ] **Step 7: Commit**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-Booster-Webservice
git add frontend/src/stores/gesture.js frontend/src/components/GesturePanel.svelte
git commit -m "feat: add JSON recording upload panel to GesturePanel"
```

---

## Task 6 — End-to-end smoke test (manual)

- [ ] **Step 1: Export a recording from demo_launcher**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python demo_launcher.py
# Select webcam → R (start) → wait 5s → E (export)
# Note the file path printed in terminal
```

- [ ] **Step 2: Verify JSON structure**

```bash
python -c "
import json, sys
f = sorted(__import__('glob').glob('/home/tdkhanh/Desktop/gesture_*.json'))[-1]
d = json.load(open(f))
print('frames:', d['metadata']['frame_count'])
print('duration:', d['metadata']['duration_s'])
print('first frame keys:', list(d['frames'][0]['angles'].keys()))
"
```

Expected output:
```
frames: <N>
duration: <seconds>
first frame keys: ['l_shoulder_pitch', 'l_shoulder_roll', 'l_elbow_pitch', 'l_elbow_yaw', 'r_shoulder_pitch', 'r_shoulder_roll', 'r_elbow_pitch', 'r_elbow_yaw']
```

- [ ] **Step 3: Upload via Web UI**

1. Start gesture-container locally (or connect to robot): `docker-compose up` or `ssh booster@misa-k1.local`
2. Open browser → `http://misa-k1.local:8080`
3. Navigate to Gesture tab → "Chạy file gesture trên robot" section
4. Click "📂 Chọn file .json" → select the exported file
5. Verify badge shows `✓ gesture_XXXXXX.json đã upload`
6. Verify file appears in recordings list below

- [ ] **Step 4: Play on robot (dry-run)**

Click **▶ Play** on the uploaded recording. Verify status badge changes to `playing...` then `idle`. Check gesture-container logs for `[DRY]` output lines.

---

## Run All Tests

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
python -m pytest tests/test_gesture_export.py -v

cd /home/tdkhanh/Desktop/Booster/Misa-Booster-Webservice
python -m pytest tests/test_recordings_upload.py -v
```

Expected: `7 passed` total across both suites.
