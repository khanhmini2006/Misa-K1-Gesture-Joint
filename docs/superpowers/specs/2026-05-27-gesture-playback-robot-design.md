# Gesture Playback Robot Service — Design Spec

**Date:** 2026-05-27  
**Branch:** feature/feedback-control  
**Status:** Approved

---

## Overview

Standalone service chạy trên robot (`misa-k1.local:8090`) để nhận file gesture JSON
export từ `demo_launcher` trên máy dev và phát lại chuyển động lên phần cứng K1.
Tách hoàn toàn khỏi `Misa-K1-Gesture-Joint` và `Misa-Booster-Webservice`.

---

## Project Structure

```
gesture-playback/          ← new standalone project (trên robot)
├── server.py              ← FastAPI app, routes, WebSocket
├── player.py              ← Playback engine + state machine
├── static/
│   └── index.html         ← Web UI (vanilla JS, no framework)
└── requirements.txt       ← fastapi, uvicorn, booster_robotics_sdk_python
```

**Thay đổi trong project hiện tại:**
- `demo_launcher.py`: sau khi export JSON thành công → tự động `POST /upload` lên robot

---

## Data Flow

```
[Máy dev]                              [Robot misa-k1.local:8090]

demo_launcher
  press E → export gesture_*.json
         ──── POST /upload ──────►  player.load(frames) → state=LOADED

[Trình duyệt mở http://misa-k1.local:8090]
  GET /        ◄─── index.html ───
  thấy file info + [▶ Play]
  bấm Play  ── POST /play ────────►  player.play() → thread start
             ◄── WebSocket /ws ───   push {state, frame, total, pct} / 100ms
  progress bar cập nhật live
  khi xong: state=IDLE → Play active
```

---

## Input Format

File JSON từ `gesture_joint/recording_export.py`:

```json
{
  "metadata": {
    "fps": 25.0,
    "frame_count": 300,
    "duration_s": 12.0,
    "created_at": "2026-05-27T14:30:22"
  },
  "frames": [
    {
      "t": 0.0,
      "angles": {
        "l_shoulder_pitch": 0.12,
        "l_shoulder_roll": -0.05,
        "l_elbow_pitch": 0.34,
        "l_elbow_yaw": 0.01,
        "r_shoulder_pitch": -0.10,
        "r_shoulder_roll": 0.08,
        "r_elbow_pitch": 0.28,
        "r_elbow_yaw": -0.02
      }
    }
  ]
}
```

---

## Player Engine (`player.py`)

### State Machine

```
IDLE → (load) → LOADED → (play) → PLAYING → (done | stop) → IDLE
```

### Class `GesturePlayer`

```python
class GesturePlayer:
    def load(frames: list[dict], metadata: dict) -> None
    def play() -> None          # spawn background thread
    def stop() -> None          # abort + return HOME
    def status() -> dict        # { state, frame, total, pct, fps, filename }
```

### Playback Loop

```
for i, frame in enumerate(frames):
    angles = JointAngles(**frame["angles"])
    JointController.send(angles)
    sleep = frames[i+1].t - frame.t  (last frame: 1/fps)
    time.sleep(sleep)
    broadcast_ws({ state, frame: i+1, total, pct })

on done → JointController.send(HOME) → state = IDLE
on stop → JointController.send(HOME) → state = IDLE
```

### JointController Setup (robot)

```python
JointController(
    cfg_path="configs/joint_limits.yaml",
    ip="",          # local SDK — không cần ip
    dry_run=False,  # gửi lệnh thật
    feedback=None   # thêm FeedbackController ở phase sau
)
```

### Safety Rules

- `play()` khi đang PLAYING → reject, trả lỗi 409
- `stop()` có thể gọi bất kỳ lúc nào → luôn send HOME trước khi dừng thread
- Upload file mới khi đang PLAYING → reject 409 (phải stop trước)

---

## API (`server.py`)

| Method | Path | Request | Response |
|--------|------|---------|----------|
| `GET` | `/` | — | `index.html` |
| `POST` | `/upload` | `multipart/form-data` field `file` | `{ ok, filename, frame_count, duration_s }` |
| `POST` | `/play` | — | `{ ok }` hoặc `{ error }` |
| `POST` | `/stop` | — | `{ ok }` |
| `GET` | `/status` | — | `{ state, frame, total, pct, filename }` |
| `GET` | `/ws` | WebSocket upgrade | push frames khi PLAYING |

### WebSocket Message Shape

```json
// Khi đang phát
{ "state": "playing", "frame": 42, "total": 300, "pct": 14.0 }

// Khi dừng / xong
{ "state": "idle" }
```

WebSocket push mỗi 100ms khi PLAYING. Client kết nối khi bấm Play, đóng khi state=IDLE.

---

## Web UI (`static/index.html`)

### Layout

```
┌─────────────────────────────────────┐
│  🤖 Gesture Playback — misa-k1      │
├─────────────────────────────────────┤
│  File: gesture_20260527_143022.json │
│  Frames: 300  Duration: 12.0s       │
│                                     │
│  ████████████░░░░░░░░  42/300 (14%) │
│                                     │
│      [  ▶ Play  ]  [  ■ Stop  ]     │
│                                     │
│  Status: PLAYING                    │
└─────────────────────────────────────┘
```

### Behavior

- Khi mở trang: `GET /status` để lấy trạng thái ban đầu
- Khi PLAYING: WebSocket kết nối tự động, progress bar cập nhật live
- Khi IDLE: WebSocket đóng, nút Play active, nút Stop disabled
- Nếu chưa có file: hiện `"No file loaded — export from demo_launcher first"`
- Nút Stop chỉ active khi PLAYING

### Implementation

- Vanilla JS, không dùng framework
- WebSocket native API
- Không cần auth, login, responsive mobile

---

## demo_launcher Changes

Thêm vào sau block export thành công:

```python
ROBOT_URL = os.environ.get("ROBOT_URL", "http://misa-k1.local:8090")

try:
    import requests
    with open(out_path, "rb") as f:
        r = requests.post(f"{ROBOT_URL}/upload",
                          files={"file": f}, timeout=5)
    if r.ok:
        print(f"[UPLOAD] → {ROBOT_URL} ✓")
    else:
        print(f"[UPLOAD] Failed: {r.status_code}")
except Exception as e:
    print(f"[UPLOAD] Skipped (robot not reachable): {e}")
```

Upload failure không block demo — chỉ print warning.

---

## Deployment

Service chạy trên robot:

```bash
# Trên robot (misa-k1.local)
cd ~/gesture-playback
pip install -r requirements.txt
uvicorn server:app --host 0.0.0.0 --port 8090
```

Tùy chọn: thêm systemd service để tự start khi robot boot.

---

## Out of Scope (phase 1)

- FeedbackController / safety monitoring (thêm sau)
- File queue (nhiều file, phát lần lượt)
- Xác thực / auth
- Responsive mobile UI
- Logging / persistence
