# Hướng dẫn vận hành — Gesture Replay K1

Tài liệu dành cho kỹ thuật viên phòng lab. Yêu cầu: biết SSH cơ bản, quen với systemd, có quyền sudo trên robot.

Mục tiêu: chạy và phát lại các file gesture JSON đã ghi sẵn lên tay robot Booster K1 (8 khớp upper body).

## Tổng quan hệ thống

```
Máy dev (bạn)                    Robot (misa-k1.local)
┌──────────────┐                ┌─────────────────────────────┐
│  frontend/   │  deploy        │  gesture-ui/                │
│  (Svelte)    │ ────────────→  │    main.py (FastAPI :8081)  │
│              │                │    gesture_runner.py         │
│              │                │    static/ (Web UI)          │
└──────────────┘                │                             │
                                │  gesture_replay/            │
                                │    build/gesture_replay     │
                                │    (C++ binary, 50Hz DDS)   │
                                │                             │
                                │  /home/booster/gesture_json/│
                                │    *.json (file gesture)    │
                                └─────────────────────────────┘
```

## A. Deploy toàn bộ hệ thống lên robot

Một lệnh duy nhất từ máy dev:

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
bash deploy_gesture_ui.sh
```

Script tự động làm 5 bước:

| Bước | Thao tác | Máy |
|------|----------|-----|
| 1/5 | Build frontend (Svelte → `static/`) | Dev |
| 2/5 | Rsync `main.py` + `gesture_runner.py` + `static/` → `/home/booster/gesture-ui/` | Robot |
| 3/5 | Rsync `gesture_replay/` source → `/home/booster/gesture_replay/` | Robot |
| 4/5 | `cmake .. && make -j$(nproc)` build C++ binary trên robot | Robot |
| 5/5 | Cài Python deps + copy service file → `systemctl daemon-reload` + `enable` + `restart` | Robot |

Sau khi deploy, Web UI có tại: **http://misa-k1.local:8081**

### Kiểm tra service đã chạy

```bash
ssh booster@misa-k1.local "systemctl status booster-gesture-ui"
```

Output mong đợi: `active (running)`.

Xem log real-time:
```bash
ssh booster@misa-k1.local "journalctl -u booster-gesture-ui -f"
```

## B. Chạy Gesture Replay qua Web UI

### B.1 Upload file gesture JSON

1. Mở trình duyệt: `http://misa-k1.local:8081`
2. Kéo thả file `.json` vào khu vực upload (hoặc bấm chọn file)
3. File được lưu vào `/home/booster/gesture_json/` trên robot
4. Danh sách file hiển thị: tên, dung lượng, thời lượng gesture

### B.2 Phát gesture

1. Bấm nút **Run** cạnh file muốn phát
2. Web UI hiển thị log real-time từ C++ binary (qua WebSocket `/ws`)
3. Có thể bấm **Stop** bất kỳ lúc nào để dừng

**Điều kiện để chạy được:**
- Robot không ở chế độ `kDamping`
- Không có service `booster-gesture-joint` nào đang chạy (conflict detection tự động)
- File JSON hợp lệ (có 8 joint angles: `l/r_shoulder_pitch`, `l/r_shoulder_roll`, `l/r_elbow_pitch`, `l/r_elbow_yaw`)

### B.3 Flow chạy thực tế (GestureRunner)

```
1. Kiểm tra conflict (booster-gesture-joint.service ?)
2. Spawn gesture_replay 127.0.0.1 <file.json>
3. Tự động gửi Enter sau 4s (sau Phase 1 ramp-in)
4. Stream stdout → WebSocket broadcast đến UI
5. Khi process exit:
   - code 0 → status: "done"
   - code ≠ 0 → status: "error" + last_error
```

## C. Chạy Gesture Replay từ command line (trực tiếp trên robot)

Khi cần test không qua Web UI:

```bash
ssh booster@misa-k1.local
cd /home/booster/gesture_replay/build
export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
./gesture_replay 127.0.0.1 /home/booster/gesture_json/ten_gesture.json
```

### Flow của binary

```
[INFO] Starting gesture replay...
[INFO] Robot mode: kWalking
[INFO] UpperBodyCustomControl(true) ret=0
[INFO] Phase 1: ramping arm control (1.5s)...   ← weight 0→0.5, giữ frame đầu
[INFO] At start position. Press ENTER to start playback...  ← chờ xác nhận
[INFO] Phase 2: playing gesture...               ← 50Hz interpolation + velocity
[INFO] Playback done.
[INFO] Phase 3: releasing arm control (2.0s)...  ← weight→0, trả quyền cho daemon
[INFO] UpperBodyCustomControl(false) — arm control returned to daemon.
```

### Các phase chi tiết

| Phase | Thời lượng | weight | Mô tả |
|-------|-----------|--------|-------|
| 1. Ramp-in | 1.5s | 0 → 0.5 | Từ từ chiếm quyền điều khiển tay, giữ nguyên vị trí frame đầu |
| — Chờ Enter | vô hạn | 0.5 | Đợi kỹ thuật viên xác nhận trước khi phát |
| 2. Playback | = duration gesture | 1.0 | Phát 50Hz: nội suy tuyến tính + feedforward velocity |
| 3. Ramp-out | 2s (0.5s nếu bấm Stop) | → 0 | Từ từ trả quyền điều khiển về daemon |

### Dừng khẩn cấp

- Bấm **Ctrl+C** tại terminal → binary nhận SIGINT, chạy Phase 3 rút gọn (0.5s)
- ScopeGuard RAII luôn chạy: `UpperBodyCustomControl(false)` + khôi phục mode cũ

## D. Chạy Live Gesture Imitation (từ camera)

Chạy trên máy dev (có GPU/webcam):

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint

# Chạy trực tiếp với webcam
python demo_joint.py

# Chạy với menu chọn nguồn (webcam/video/speed control)
python demo_launcher.py
```

### Pipeline

```
Camera/Video → MediaPipe PoseLandmarker (50-80ms/frame)
             → JointMapper (geometric decomposition → 8 joint angles)
             → OneEuroFilter (per-joint noise filter)
             → JointController (dry_run=True trên dev, gửi qua SDK trên robot)
```

Phím tắt trong demo:
| Phím | Chức năng |
|------|-----------|
| Q | Thoát |
| (launcher) ↑/↓ | Chọn nguồn input |
| (launcher) Enter | Xác nhận & chạy |
| (launcher) B | Browse file thủ công |

## E. Chạy MuJoCo Simulation

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint

# Demo với webcam + robot ảo
python sim/joint_sim.py --demo

# Chạy với video file
python sim/joint_sim.py --input video.mp4
```

Yêu cầu: file `../../booster_assets/robots/K1/K1_22dof.xml` tồn tại.

## F. Quản lý service systemd

```bash
# Kiểm tra trạng thái
sudo systemctl status booster-gesture-ui

# Restart sau khi deploy
sudo systemctl restart booster-gesture-ui

# Dừng (khi cần chạy gesture-joint service thay thế)
sudo systemctl stop booster-gesture-ui

# Xem log
journalctl -u booster-gesture-ui -f        # real-time
journalctl -u booster-gesture-ui -n 50     # 50 dòng cuối
```

Service config: `/etc/systemd/system/booster-gesture-ui.service`
- WorkingDirectory: `/home/booster/gesture-ui`
- User: `booster`
- Auto-restart sau 5s nếu crash
- Source ROS2 environment trước khi chạy `main.py`

## G. Cấu trúc file gesture JSON

File JSON hợp lệ để replay phải có format:

```json
{
  "metadata": {
    "fps": 10.0,
    "frame_count": 50,
    "duration_s": 5.0,
    "created_at": "2026-06-30T12:00:00"
  },
  "frames": [
    {
      "t": 0.0,
      "angles": {
        "l_shoulder_pitch": 0.0,
        "l_shoulder_roll": -1.57,
        "l_elbow_pitch": 0.0,
        "l_elbow_yaw": 0.0,
        "r_shoulder_pitch": 0.0,
        "r_shoulder_roll": 1.57,
        "r_elbow_pitch": 0.0,
        "r_elbow_yaw": 0.0
      }
    }
  ]
}
```

File lưu tại: `/home/booster/gesture_json/` (ghi đè bằng biến môi trường `GESTURE_DIR`).

## H. Development (chạy trên máy dev)

### Frontend dev server (hot reload)

```bash
cd frontend
npm install
npm run dev
# Mở http://localhost:5173 — proxy API về localhost:8081
```

### FastAPI dev server

```bash
python main.py
# http://localhost:8081 — serve static/ + API
```

Không cần robot để dev UI — `GestureRunner` sẽ fail vì không có binary `gesture_replay`, nhưng API upload/list/delete vẫn hoạt động bình thường.
