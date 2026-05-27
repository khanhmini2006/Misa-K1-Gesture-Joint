# Gesture Playback Robot Service — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Xây dựng standalone service `gesture-playback/` chạy trên robot K1, nhận file JSON gesture từ máy dev qua HTTP, phát lại chuyển động lên phần cứng, với Web UI tại `http://misa-k1.local:8090`.

**Architecture:** FastAPI service (port 8090) serve web UI + REST API + WebSocket. GesturePlayer chạy playback trong background thread, đọc JointAngles từ frames JSON và gửi qua SDK. demo_launcher tự động upload sau khi export.

**Tech Stack:** Python 3.10+, FastAPI, uvicorn, booster_robotics_sdk_python, PyYAML, requests (dev machine)

**Spec:** `docs/superpowers/specs/2026-05-27-gesture-playback-robot-design.md`

---

## File Map

**New project `gesture-playback/`** (tạo mới, standalone):

| File | Trách nhiệm |
|------|------------|
| `gesture-playback/types.py` | JointAngles dataclass (không phụ thuộc mediapipe) |
| `gesture-playback/controller.py` | JointController wrapper SDK (dry_run support) |
| `gesture-playback/player.py` | GesturePlayer — state machine + playback loop |
| `gesture-playback/server.py` | FastAPI app — routes + WebSocket |
| `gesture-playback/static/index.html` | Web UI (vanilla JS) |
| `gesture-playback/configs/joint_limits.yaml` | Copy từ gesture_joint/configs/ |
| `gesture-playback/requirements.txt` | Dependencies |
| `gesture-playback/tests/test_player.py` | Tests cho GesturePlayer |
| `gesture-playback/tests/test_server.py` | Tests cho API endpoints |

**Modify existing:**

| File | Thay đổi |
|------|---------|
| `demo_launcher.py` | Thêm auto-upload sau khi export JSON |

---

## Task 1: Project scaffold

**Files:**
- Create: `gesture-playback/requirements.txt`
- Create: `gesture-playback/configs/joint_limits.yaml`
- Create: `gesture-playback/tests/__init__.py`
- Create: `gesture-playback/static/.gitkeep`

- [ ] **Step 1: Tạo thư mục project**

```bash
mkdir -p gesture-playback/configs gesture-playback/static gesture-playback/tests
touch gesture-playback/tests/__init__.py gesture-playback/static/.gitkeep
```

- [ ] **Step 2: Tạo requirements.txt**

```
# gesture-playback/requirements.txt
fastapi==0.111.0
uvicorn[standard]==0.29.0
pyyaml>=6.0
python-multipart>=0.0.9
requests>=2.31.0
pytest>=8.0
httpx>=0.27.0
websockets>=12.0
```

- [ ] **Step 3: Copy joint_limits.yaml từ project hiện tại**

```bash
cp gesture_joint/configs/joint_limits.yaml gesture-playback/configs/joint_limits.yaml
```

Verify file tồn tại và có section `control.duration_ms`:
```bash
grep "duration_ms" gesture-playback/configs/joint_limits.yaml
# Expected: duration_ms: 100
```

- [ ] **Step 4: Install dependencies**

```bash
cd gesture-playback
pip install -r requirements.txt
```

- [ ] **Step 5: Commit**

```bash
git add gesture-playback/
git commit -m "chore: scaffold gesture-playback project"
```

---

## Task 2: types.py — JointAngles dataclass

**Files:**
- Create: `gesture-playback/types.py`

JointAngles standalone, không import mediapipe hay gesture_joint.
HOME angles: `l_shoulder_roll=-1.570`, `r_shoulder_roll=+1.570`, tất cả còn lại `0.0`.

- [ ] **Step 1: Tạo types.py**

```python
# gesture-playback/types.py
from __future__ import annotations
from dataclasses import dataclass


@dataclass
class JointAngles:
    """8-DOF arm angles for K1 Geek.

    HOME position: arms hanging down (l_shoulder_roll=-1.570, r_shoulder_roll=+1.570).
    valid=False means do not send this frame.
    """
    l_shoulder_pitch: float = 0.0
    l_shoulder_roll:  float = -1.570
    l_elbow_pitch:    float = 0.0
    l_elbow_yaw:      float = 0.0
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570
    r_elbow_pitch:    float = 0.0
    r_elbow_yaw:      float = 0.0
    valid: bool = True

    @classmethod
    def home(cls) -> "JointAngles":
        return cls()

    @classmethod
    def from_dict(cls, d: dict) -> "JointAngles":
        return cls(
            l_shoulder_pitch=d["l_shoulder_pitch"],
            l_shoulder_roll=d["l_shoulder_roll"],
            l_elbow_pitch=d["l_elbow_pitch"],
            l_elbow_yaw=d["l_elbow_yaw"],
            r_shoulder_pitch=d["r_shoulder_pitch"],
            r_shoulder_roll=d["r_shoulder_roll"],
            r_elbow_pitch=d["r_elbow_pitch"],
            r_elbow_yaw=d["r_elbow_yaw"],
            valid=True,
        )
```

- [ ] **Step 2: Verify import**

```bash
cd gesture-playback
python -c "from types import JointAngles; print(JointAngles.home())"
# Expected: JointAngles(l_shoulder_pitch=0.0, l_shoulder_roll=-1.57, ...)
```

- [ ] **Step 3: Commit**

```bash
git add gesture-playback/types.py
git commit -m "feat(playback): add JointAngles dataclass"
```

---

## Task 3: controller.py — JointController

**Files:**
- Create: `gesture-playback/controller.py`

Minimal JointController: wrap SDK ArmController, support dry_run, không có feedback/safety (phase 2).
SDK naming bug (xem arm_controller.py gốc): `kLeftYaw=4` = Elbow Pitch, `kLeftElbow=5` = Elbow Yaw.

- [ ] **Step 1: Tạo controller.py**

```python
# gesture-playback/controller.py
from __future__ import annotations
import yaml
from types import JointAngles

try:
    from booster_robotics_sdk_python import ChannelFactory
    from booster_robotics_sdk_python import ArmController as _SdkArm
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False

# SDK index mapping (naming bug: enum names do not match physical joints)
_L_PITCH     = 2
_L_ROLL      = 3
_L_ELBOW     = 4   # kLeftYaw  -> physically Left Elbow Pitch
_L_ELBOW_YAW = 5   # kLeftElbow -> physically Left Elbow Yaw
_R_PITCH     = 6
_R_ROLL      = 7
_R_ELBOW     = 8   # kRightYaw -> physically Right Elbow Pitch
_R_ELBOW_YAW = 9   # kRightElbow -> physically Right Elbow Yaw


class JointController:
    """Send JointAngles to K1 via SDK ArmController.

    dry_run=True: log commands, do NOT send to hardware.
    Automatically falls back to dry_run if SDK not installed.
    """

    def __init__(
        self,
        cfg_path: str = "configs/joint_limits.yaml",
        ip: str = "",
        dry_run: bool = False,
    ):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._duration_ms = cfg["control"]["duration_ms"]
        self._dry_run = dry_run or not SDK_AVAILABLE

        if not self._dry_run:
            ChannelFactory.Instance().Init(0, ip)
            self._arm = _SdkArm(ip)
        else:
            self._arm = None
            if not SDK_AVAILABLE:
                print("[JointCtrl] SDK not available -- dry-run mode")

    def send(self, angles: JointAngles) -> bool:
        if not angles.valid:
            return False
        if self._dry_run:
            print(
                f"[DRY] L p={angles.l_shoulder_pitch:+.3f} r={angles.l_shoulder_roll:+.3f} "
                f"ep={angles.l_elbow_pitch:+.3f} ey={angles.l_elbow_yaw:+.3f} | "
                f"R p={angles.r_shoulder_pitch:+.3f} r={angles.r_shoulder_roll:+.3f} "
                f"ep={angles.r_elbow_pitch:+.3f} ey={angles.r_elbow_yaw:+.3f}"
            )
            return True
        d = self._duration_ms
        ok = (
            self._arm
            .ControlArm(_L_PITCH,     angles.l_shoulder_pitch, d)
            .ControlArm(_L_ROLL,      angles.l_shoulder_roll,  d)
            .ControlArm(_L_ELBOW,     angles.l_elbow_pitch,    d)
            .ControlArm(_L_ELBOW_YAW, angles.l_elbow_yaw,      d)
            .ControlArm(_R_PITCH,     angles.r_shoulder_pitch, d)
            .ControlArm(_R_ROLL,      angles.r_shoulder_roll,  d)
            .ControlArm(_R_ELBOW,     angles.r_elbow_pitch,    d)
            .ControlArm(_R_ELBOW_YAW, angles.r_elbow_yaw,      d)
            .Finish()
        )
        return bool(ok)

    def close(self) -> None:
        if self._arm:
            self._arm.Close()

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
```

- [ ] **Step 2: Verify import (dry_run)**

```bash
cd gesture-playback
python -c "from controller import JointController; c = JointController(dry_run=True); print('ok')"
# Expected: ok  (hoac "[JointCtrl] SDK not available -- dry-run mode\nok")
```

- [ ] **Step 3: Commit**

```bash
git add gesture-playback/controller.py
git commit -m "feat(playback): add JointController wrapper"
```

---

## Task 4: player.py — GesturePlayer + tests

**Files:**
- Create: `gesture-playback/player.py`
- Create: `gesture-playback/tests/test_player.py`

State machine: `IDLE -> LOADED -> PLAYING -> IDLE`.
Playback chạy trong background thread, sleep theo timestamp diff giữa frames.
Khi done/stop: gửi HOME angles.

- [ ] **Step 1: Viết failing tests**

```python
# gesture-playback/tests/test_player.py
import time
import pytest
from types import JointAngles
from player import GesturePlayer


class _FakeController:
    """Captures sent angles without SDK."""
    def __init__(self):
        self.sent: list[JointAngles] = []
    def send(self, angles: JointAngles) -> bool:
        self.sent.append(angles)
        return True
    def close(self): pass


FRAMES_2 = [
    {"t": 0.0,  "angles": {"l_shoulder_pitch": 0.1, "l_shoulder_roll": -1.0,
                             "l_elbow_pitch": 0.2, "l_elbow_yaw": 0.0,
                             "r_shoulder_pitch": -0.1, "r_shoulder_roll": 1.0,
                             "r_elbow_pitch": 0.3, "r_elbow_yaw": 0.0}},
    {"t": 0.04, "angles": {"l_shoulder_pitch": 0.2, "l_shoulder_roll": -0.9,
                             "l_elbow_pitch": 0.3, "l_elbow_yaw": 0.0,
                             "r_shoulder_pitch": -0.2, "r_shoulder_roll": 0.9,
                             "r_elbow_pitch": 0.4, "r_elbow_yaw": 0.0}},
]
METADATA = {"fps": 25.0, "frame_count": 2, "duration_s": 0.04}


def test_initial_state_is_idle():
    p = GesturePlayer(_FakeController())
    s = p.status()
    assert s["state"] == "idle"
    assert s["frame"] == 0
    assert s["total"] == 0
    assert s["filename"] == ""


def test_load_transitions_to_loaded():
    p = GesturePlayer(_FakeController())
    p.load(FRAMES_2, METADATA, "test.json")
    s = p.status()
    assert s["state"] == "loaded"
    assert s["total"] == 2
    assert s["filename"] == "test.json"


def test_play_transitions_to_playing_then_idle():
    ctrl = _FakeController()
    p = GesturePlayer(ctrl)
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    assert p.status()["state"] == "playing"
    time.sleep(0.3)  # wait for 2-frame playback + HOME
    assert p.status()["state"] == "idle"


def test_play_sends_frames_then_home():
    ctrl = _FakeController()
    p = GesturePlayer(ctrl)
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    time.sleep(0.3)
    # 2 frames + 1 HOME
    assert len(ctrl.sent) == 3
    # Last sent is HOME
    home = JointAngles.home()
    last = ctrl.sent[-1]
    assert last.l_shoulder_roll == home.l_shoulder_roll
    assert last.r_shoulder_roll == home.r_shoulder_roll


def test_play_raises_when_already_playing():
    p = GesturePlayer(_FakeController())
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    with pytest.raises(RuntimeError, match="Already playing"):
        p.play()
    p.stop()


def test_play_raises_when_no_file_loaded():
    p = GesturePlayer(_FakeController())
    with pytest.raises(RuntimeError, match="No file loaded"):
        p.play()


def test_load_raises_when_playing():
    p = GesturePlayer(_FakeController())
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    with pytest.raises(RuntimeError, match="Cannot load while playing"):
        p.load(FRAMES_2, METADATA, "test2.json")
    p.stop()


def test_stop_sends_home_and_returns_idle():
    ctrl = _FakeController()
    p = GesturePlayer(ctrl)
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    time.sleep(0.01)
    p.stop()
    assert p.status()["state"] == "idle"
    # HOME was sent
    assert any(a.l_shoulder_roll == JointAngles.home().l_shoulder_roll for a in ctrl.sent)
```

- [ ] **Step 2: Run tests — verify fail**

```bash
cd gesture-playback
pytest tests/test_player.py -v 2>&1 | head -20
# Expected: ImportError hoac ModuleNotFoundError (player chua ton tai)
```

- [ ] **Step 3: Implement player.py**

```python
# gesture-playback/player.py
from __future__ import annotations
import threading
import time
from enum import Enum
from typing import Optional

from types import JointAngles
from controller import JointController


class State(Enum):
    IDLE    = "idle"
    LOADED  = "loaded"
    PLAYING = "playing"


class GesturePlayer:
    """Play back a gesture JSON recording on K1 hardware.

    Thread-safe: load/play/stop/status can be called from any thread.
    Playback runs in a background daemon thread.
    On completion or stop: sends HOME angles before returning to IDLE.
    """

    def __init__(self, ctrl: JointController):
        self._ctrl = ctrl
        self._state = State.IDLE
        self._frames: list[dict] = []
        self._metadata: dict = {}
        self._filename: str = ""
        self._frame_idx: int = 0
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def load(self, frames: list[dict], metadata: dict, filename: str = "") -> None:
        with self._lock:
            if self._state == State.PLAYING:
                raise RuntimeError("Cannot load while playing")
            self._frames = frames
            self._metadata = metadata
            self._filename = filename
            self._frame_idx = 0
            self._state = State.LOADED

    def play(self) -> None:
        with self._lock:
            if self._state == State.PLAYING:
                raise RuntimeError("Already playing")
            if self._state == State.IDLE:
                raise RuntimeError("No file loaded")
            self._stop_event.clear()
            self._frame_idx = 0
            self._state = State.PLAYING
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._send_home()
        with self._lock:
            self._state = State.IDLE

    def status(self) -> dict:
        with self._lock:
            total = len(self._frames)
            frame = self._frame_idx
            pct   = round(frame / total * 100, 1) if total > 0 else 0.0
            return {
                "state":    self._state.value,
                "frame":    frame,
                "total":    total,
                "pct":      pct,
                "filename": self._filename,
            }

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _run(self) -> None:
        frames = self._frames
        n = len(frames)
        fps = self._metadata.get("fps", 25.0)

        for i, frame in enumerate(frames):
            if self._stop_event.is_set():
                break
            angles = JointAngles.from_dict(frame["angles"])
            self._ctrl.send(angles)
            with self._lock:
                self._frame_idx = i + 1

            # Sleep until next frame timestamp
            if i + 1 < n:
                sleep_s = frames[i + 1]["t"] - frame["t"]
            else:
                sleep_s = 1.0 / fps
            if sleep_s > 0:
                time.sleep(sleep_s)

        self._send_home()
        with self._lock:
            self._state = State.IDLE

    def _send_home(self) -> None:
        self._ctrl.send(JointAngles.home())
```

- [ ] **Step 4: Run tests — verify pass**

```bash
cd gesture-playback
pytest tests/test_player.py -v
# Expected: 8 passed
```

- [ ] **Step 5: Commit**

```bash
git add gesture-playback/player.py gesture-playback/tests/test_player.py
git commit -m "feat(playback): GesturePlayer state machine + tests"
```

---

## Task 5: server.py — FastAPI routes

**Files:**
- Create: `gesture-playback/server.py`
- Create: `gesture-playback/tests/test_server.py`

Upload nhận multipart JSON -> `player.load()`. Play/Stop/Status delegate sang player.
WebSocket poll status mỗi 100ms khi PLAYING.

- [ ] **Step 1: Viết failing tests cho API**

```python
# gesture-playback/tests/test_server.py
import json
import pytest
from fastapi.testclient import TestClient


@pytest.fixture
def client(monkeypatch):
    """TestClient with dry_run player."""
    import player as player_mod
    import server
    from types import JointAngles

    class _FakeCtrl:
        def send(self, a): return True
        def close(self): pass

    p = player_mod.GesturePlayer(_FakeCtrl())
    monkeypatch.setattr(server, "player", p)
    return TestClient(server.app)


_RECORDING = {
    "metadata": {"fps": 25.0, "frame_count": 2, "duration_s": 0.04,
                 "created_at": "2026-05-27T00:00:00"},
    "frames": [
        {"t": 0.0,  "angles": {"l_shoulder_pitch": 0.0, "l_shoulder_roll": -1.57,
                                "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
                                "r_shoulder_pitch": 0.0, "r_shoulder_roll": 1.57,
                                "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0}},
        {"t": 0.04, "angles": {"l_shoulder_pitch": 0.1, "l_shoulder_roll": -1.57,
                                "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
                                "r_shoulder_pitch": -0.1, "r_shoulder_roll": 1.57,
                                "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0}},
    ],
}


def test_status_initial_idle(client):
    r = client.get("/status")
    assert r.status_code == 200
    assert r.json()["state"] == "idle"


def test_upload_returns_ok(client):
    data = json.dumps(_RECORDING).encode()
    r = client.post("/upload",
                    files={"file": ("gesture_test.json", data, "application/json")})
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is True
    assert body["filename"] == "gesture_test.json"
    assert body["frame_count"] == 2
    assert body["duration_s"] == pytest.approx(0.04)


def test_status_loaded_after_upload(client):
    data = json.dumps(_RECORDING).encode()
    client.post("/upload", files={"file": ("g.json", data, "application/json")})
    r = client.get("/status")
    assert r.json()["state"] == "loaded"


def test_play_returns_ok(client):
    data = json.dumps(_RECORDING).encode()
    client.post("/upload", files={"file": ("g.json", data, "application/json")})
    r = client.post("/play")
    assert r.status_code == 200
    assert r.json()["ok"] is True


def test_play_without_upload_returns_409(client):
    r = client.post("/play")
    assert r.status_code == 409
    assert "error" in r.json()


def test_stop_returns_ok(client):
    r = client.post("/stop")
    assert r.status_code == 200
    assert r.json()["ok"] is True


def test_upload_while_playing_returns_409(client):
    import time
    data = json.dumps(_RECORDING).encode()
    client.post("/upload", files={"file": ("g.json", data, "application/json")})
    client.post("/play")
    r = client.post("/upload",
                    files={"file": ("g2.json", data, "application/json")})
    assert r.status_code == 409
    client.post("/stop")


def test_upload_invalid_json_returns_400(client):
    r = client.post("/upload",
                    files={"file": ("bad.json", b"not json", "application/json")})
    assert r.status_code == 400
```

- [ ] **Step 2: Run tests — verify fail**

```bash
cd gesture-playback
pytest tests/test_server.py -v 2>&1 | head -10
# Expected: ImportError (server.py chua ton tai)
```

- [ ] **Step 3: Implement server.py**

```python
# gesture-playback/server.py
from __future__ import annotations
import asyncio
import json
import os
from pathlib import Path

from fastapi import FastAPI, File, HTTPException, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from controller import JointController
from player import GesturePlayer

# ---------------------------------------------------------------------------
# App & player singleton
# ---------------------------------------------------------------------------

app = FastAPI(title="Gesture Playback", version="1.0.0")

_ctrl = JointController(
    cfg_path=str(Path(__file__).parent / "configs" / "joint_limits.yaml"),
    ip="",
    dry_run=bool(os.environ.get("DRY_RUN", "")),
)
player = GesturePlayer(_ctrl)

STATIC_DIR = Path(__file__).parent / "static"
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

# ---------------------------------------------------------------------------
# Routes
# ---------------------------------------------------------------------------

@app.get("/")
async def index():
    return FileResponse(str(STATIC_DIR / "index.html"))


@app.post("/upload")
async def upload(file: UploadFile = File(...)):
    if player.status()["state"] == "playing":
        raise HTTPException(status_code=409,
                            detail={"error": "Cannot upload while playing"})
    raw = await file.read()
    try:
        recording = json.loads(raw)
    except json.JSONDecodeError as e:
        raise HTTPException(status_code=400, detail={"error": f"Invalid JSON: {e}"})
    frames   = recording["frames"]
    metadata = recording["metadata"]
    player.load(frames, metadata, filename=file.filename or "unknown.json")
    return {
        "ok":          True,
        "filename":    file.filename,
        "frame_count": metadata["frame_count"],
        "duration_s":  metadata["duration_s"],
    }


@app.post("/play")
async def play():
    try:
        player.play()
    except RuntimeError as e:
        raise HTTPException(status_code=409, detail={"error": str(e)})
    return {"ok": True}


@app.post("/stop")
async def stop():
    player.stop()
    return {"ok": True}


@app.get("/status")
async def status():
    return player.status()


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            s = player.status()
            await ws.send_json(s)
            if s["state"] == "idle":
                break
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        pass
```

- [ ] **Step 4: Run tests — verify pass**

```bash
cd gesture-playback
pytest tests/test_server.py -v
# Expected: 8 passed
```

- [ ] **Step 5: Commit**

```bash
git add gesture-playback/server.py gesture-playback/tests/test_server.py
git commit -m "feat(playback): FastAPI server -- upload/play/stop/status/ws"
```

---

## Task 6: static/index.html — Web UI

**Files:**
- Create: `gesture-playback/static/index.html`

Vanilla JS. Khi mở: GET /status. Khi PLAYING: WebSocket connect, progress bar live.
Nút Stop active khi PLAYING, nút Play active khi LOADED. Dùng DOM textContent thay
vi innerHTML de tranh XSS — filename den tu server duoc escape qua textContent.

- [ ] **Step 1: Tạo index.html**

```html
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <title>Gesture Playback</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      font-family: 'Segoe UI', system-ui, sans-serif;
      background: #0f1117;
      color: #e8eaf0;
      display: flex;
      justify-content: center;
      align-items: center;
      min-height: 100vh;
    }
    .card {
      background: #1a1d2e;
      border: 1px solid #2a2d3e;
      border-radius: 12px;
      padding: 36px 40px;
      width: 480px;
      box-shadow: 0 8px 32px rgba(0,0,0,0.4);
    }
    h1 {
      font-size: 1.1rem;
      font-weight: 600;
      color: #7c83fd;
      letter-spacing: 0.05em;
      text-transform: uppercase;
      margin-bottom: 28px;
    }
    .info-row { font-size: 0.82rem; color: #8b91a8; margin-bottom: 6px; }
    .info-val { color: #c8cde8; font-weight: 500; }
    .no-file { font-size: 0.85rem; color: #555870; font-style: italic; margin-bottom: 6px; }
    .progress-wrap {
      background: #252838;
      border-radius: 6px;
      height: 10px;
      margin: 24px 0 8px;
      overflow: hidden;
    }
    .progress-bar {
      height: 100%;
      background: linear-gradient(90deg, #7c83fd, #a78bfa);
      border-radius: 6px;
      width: 0%;
      transition: width 0.1s linear;
    }
    .progress-label {
      font-size: 0.75rem;
      color: #6b7099;
      text-align: right;
      margin-bottom: 24px;
    }
    .buttons { display: flex; gap: 12px; margin-bottom: 20px; }
    button {
      flex: 1; padding: 11px 0; border: none; border-radius: 8px;
      font-size: 0.9rem; font-weight: 600; cursor: pointer;
      transition: opacity 0.15s, transform 0.1s;
    }
    button:disabled { opacity: 0.3; cursor: not-allowed; transform: none; }
    button:not(:disabled):active { transform: scale(0.97); }
    #btn-play { background: #7c83fd; color: #fff; }
    #btn-stop { background: #e05c6e; color: #fff; }
    .status-badge {
      display: inline-block; padding: 3px 10px; border-radius: 20px;
      font-size: 0.75rem; font-weight: 600; text-transform: uppercase;
      letter-spacing: 0.08em;
    }
    .badge-idle    { background: #252838; color: #6b7099; }
    .badge-loaded  { background: #1e3048; color: #5ba8e8; }
    .badge-playing { background: #2a1e3e; color: #a78bfa; }
  </style>
</head>
<body>
<div class="card">
  <h1>Gesture Playback -- misa-k1</h1>

  <div id="file-info"></div>

  <div class="progress-wrap">
    <div class="progress-bar" id="progress-bar"></div>
  </div>
  <div class="progress-label" id="progress-label">--</div>

  <div class="buttons">
    <button id="btn-play" disabled onclick="doPlay()">Play</button>
    <button id="btn-stop" disabled onclick="doStop()">Stop</button>
  </div>

  <div>Status: <span class="status-badge badge-idle" id="status-badge">idle</span></div>
</div>

<script>
  "use strict";
  let ws = null;

  function el(id) { return document.getElementById(id); }

  function setFileInfo(s) {
    const info = el('file-info');
    while (info.firstChild) info.removeChild(info.firstChild);
    if (s.total > 0) {
      const r1 = document.createElement('p');
      r1.className = 'info-row';
      r1.textContent = 'File: ';
      const v1 = document.createElement('span');
      v1.className = 'info-val';
      v1.textContent = s.filename || '--';
      r1.appendChild(v1);
      const r2 = document.createElement('p');
      r2.className = 'info-row';
      r2.textContent = 'Frames: ';
      const v2 = document.createElement('span');
      v2.className = 'info-val';
      v2.textContent = String(s.total);
      r2.appendChild(v2);
      info.appendChild(r1);
      info.appendChild(r2);
    } else {
      const p = document.createElement('p');
      p.className = 'no-file';
      p.textContent = 'No file loaded -- export from demo_launcher first';
      info.appendChild(p);
    }
  }

  function applyStatus(s) {
    const badge   = el('status-badge');
    const bar     = el('progress-bar');
    const label   = el('progress-label');
    const btnPlay = el('btn-play');
    const btnStop = el('btn-stop');

    badge.textContent = s.state;
    badge.className   = 'status-badge badge-' + s.state;

    if (s.total > 0) {
      bar.style.width  = s.pct + '%';
      label.textContent = s.frame + ' / ' + s.total + '  (' + s.pct + '%)';
    } else {
      bar.style.width  = '0%';
      label.textContent = '--';
    }

    setFileInfo(s);

    btnPlay.disabled = (s.state === 'playing' || s.state === 'idle');
    btnStop.disabled = (s.state !== 'playing');
  }

  async function fetchStatus() {
    try {
      const r = await fetch('/status');
      const s = await r.json();
      applyStatus(s);
      if (s.state === 'playing') openWS();
    } catch(e) { console.warn('status fetch failed', e); }
  }

  function openWS() {
    if (ws && ws.readyState < 2) return;
    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    ws = new WebSocket(proto + '://' + location.host + '/ws');
    ws.onmessage = function(e) { applyStatus(JSON.parse(e.data)); };
    ws.onclose   = function() { fetchStatus(); };
  }

  async function doPlay() {
    await fetch('/play', { method: 'POST' });
    openWS();
  }

  async function doStop() {
    await fetch('/stop', { method: 'POST' });
    if (ws) ws.close();
    await fetchStatus();
  }

  fetchStatus();
  setInterval(function() {
    if (!ws || ws.readyState >= 2) fetchStatus();
  }, 3000);
</script>
</body>
</html>
```

- [ ] **Step 2: Chạy server thử trên máy dev**

```bash
cd gesture-playback
DRY_RUN=1 uvicorn server:app --port 8090 --reload
```

Mở `http://localhost:8090` — verify UI hien "No file loaded".

- [ ] **Step 3: Commit**

```bash
git add gesture-playback/static/index.html
git commit -m "feat(playback): web UI with WebSocket progress bar"
```

---

## Task 7: demo_launcher.py — auto upload

**Files:**
- Modify: `demo_launcher.py`

Thêm auto-upload sau block export. ROBOT_URL từ env var. Upload failure không block demo.

- [ ] **Step 1: Tìm vị trí block export**

```bash
grep -n "EXPORT.*Saved\|_upload_to_robot" demo_launcher.py
# Expected: dong print EXPORT Saved, chua co _upload_to_robot
```

- [ ] **Step 2: Thêm ROBOT_URL và hàm `_upload_to_robot` vào cuối file, trước `main()`**

Thêm đoạn này ngay trước dòng `def main():`:

```python
ROBOT_URL = os.environ.get("ROBOT_URL", "http://misa-k1.local:8090")


def _upload_to_robot(path: str) -> None:
    """Upload exported JSON to robot playback service. Non-blocking on failure."""
    try:
        import requests as _req
        with open(path, "rb") as f:
            r = _req.post(
                f"{ROBOT_URL}/upload",
                files={"file": (os.path.basename(path), f, "application/json")},
                timeout=5,
            )
        if r.ok:
            data = r.json()
            print(f"[UPLOAD] -> {ROBOT_URL}  ({data.get('frame_count', 0)} frames) OK")
        else:
            print(f"[UPLOAD] Failed: HTTP {r.status_code}")
    except Exception as e:
        print(f"[UPLOAD] Skipped (robot not reachable): {e}")
```

- [ ] **Step 3: Gọi `_upload_to_robot` sau dòng print EXPORT Saved**

Tìm dòng:
```python
print(f"[EXPORT] Saved {len(_rec_buffer)} frames → {out_path}")
```

Thêm ngay sau:
```python
_upload_to_robot(out_path)
```

- [ ] **Step 4: Verify thay đổi**

```bash
grep -A 2 "EXPORT.*Saved" demo_launcher.py
# Expected:
#     print(f"[EXPORT] Saved ... -> {out_path}")
#     _upload_to_robot(out_path)
```

- [ ] **Step 5: Test upload failure không crash demo**

```bash
ROBOT_URL=http://localhost:9999 python -c "
import os, sys
sys.path.insert(0, '.')
from demo_launcher import _upload_to_robot
_upload_to_robot('/tmp/does_not_exist.json')
print('no crash OK')
"
# Expected: [UPLOAD] Skipped ... \n no crash OK
```

- [ ] **Step 6: Commit**

```bash
git add demo_launcher.py
git commit -m "feat: auto-upload gesture JSON to robot after export"
```

---

## Task 8: Smoke test end-to-end

- [ ] **Step 1: Chạy toàn bộ tests**

```bash
cd gesture-playback
pytest tests/ -v
# Expected: 16 passed (8 player + 8 server)
```

- [ ] **Step 2: Start server dry_run**

```bash
cd gesture-playback
DRY_RUN=1 uvicorn server:app --host 0.0.0.0 --port 8090
```

- [ ] **Step 3: Upload + play qua curl**

```bash
cat > /tmp/gesture_smoke.json << 'ENDJSON'
{"metadata":{"fps":25.0,"frame_count":2,"duration_s":0.04,"created_at":"2026-05-27T00:00:00"},"frames":[{"t":0.0,"angles":{"l_shoulder_pitch":0.0,"l_shoulder_roll":-1.57,"l_elbow_pitch":0.0,"l_elbow_yaw":0.0,"r_shoulder_pitch":0.0,"r_shoulder_roll":1.57,"r_elbow_pitch":0.0,"r_elbow_yaw":0.0}},{"t":0.04,"angles":{"l_shoulder_pitch":0.1,"l_shoulder_roll":-1.57,"l_elbow_pitch":0.0,"l_elbow_yaw":0.0,"r_shoulder_pitch":-0.1,"r_shoulder_roll":1.57,"r_elbow_pitch":0.0,"r_elbow_yaw":0.0}}]}
ENDJSON

curl -s -X POST http://localhost:8090/upload \
  -F "file=@/tmp/gesture_smoke.json" | python3 -m json.tool
# Expected: {"ok": true, "filename": "gesture_smoke.json", "frame_count": 2, "duration_s": 0.04}

curl -s http://localhost:8090/status | python3 -m json.tool
# Expected: {"state": "loaded", ...}

curl -s -X POST http://localhost:8090/play | python3 -m json.tool
# Expected: {"ok": true}

sleep 0.5

curl -s http://localhost:8090/status | python3 -m json.tool
# Expected: {"state": "idle", ...}
```

- [ ] **Step 4: Verify Web UI trong browser**

Mở `http://localhost:8090`:
- Upload xong: ten file + so frames hien thi, nut Play active
- Bam Play: progress bar chay
- Khi xong: state = idle, Play active lai

- [ ] **Step 5: Final commit**

```bash
cd gesture-playback
git add .
git commit -m "chore: gesture-playback smoke test verified"
```

---

## Deploy lên robot

```bash
# Tren may dev: copy project sang robot
scp -r gesture-playback/ booster@misa-k1.local:~/

# SSH vao robot
ssh booster@misa-k1.local

# Install va chay (khong co DRY_RUN = gui lenh that)
cd ~/gesture-playback
pip install -r requirements.txt
uvicorn server:app --host 0.0.0.0 --port 8090
```

Mo `http://misa-k1.local:8090` tren may dev de verify.
