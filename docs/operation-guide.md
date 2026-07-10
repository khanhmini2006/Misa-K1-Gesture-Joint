# Hướng dẫn vận hành — Gesture Replay K1

Tài liệu dành cho kỹ thuật viên phòng lab. Yêu cầu: biết SSH cơ bản, quen với systemd, có quyền sudo trên robot.

Mục tiêu: chạy và phát lại các file gesture JSON (ghi từ camera hoặc import từ CSV có sẵn) lên tay robot Booster K1 (8 khớp upper body).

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

## Mục lục

| Phần | Nội dung |
|------|----------|
| [A](#a-deploy-toàn-bộ-hệ-thống-lên-robot) | Deploy toàn bộ hệ thống lên robot |
| [B](#b-chạy-gesture-replay-qua-web-ui) | Chạy Gesture Replay qua Web UI |
| [C](#c-chạy-gesture-replay-từ-command-line-trực-tiếp-trên-robot) | Chạy Gesture Replay từ command line |
| [D](#d-chạy-live-gesture-imitation-từ-camera) | Chạy Live Gesture Imitation (từ camera) |
| [E](#e-chạy-mujoco-simulation) | Chạy MuJoCo Simulation |
| [F](#f-preview--convert-csv-joint-angle-có-sẵn) | Preview / convert CSV joint-angle có sẵn |
| [G](#g-quản-lý-service-systemd) | Quản lý service systemd |
| [H](#h-cấu-trúc-file-gesture-json) | Cấu trúc file gesture JSON |
| [I](#i-development-chạy-trên-máy-dev) | Development (chạy trên máy dev) |

## Quy trình nhanh: CSV → Robot thật

Áp dụng khi đã có sẵn file CSV joint-angle (ví dụ output GMR retargeting) và muốn phát lên robot thật, không qua camera/MediaPipe.

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint

# 1. Preview trong MuJoCo trước khi tin tưởng trajectory (khuyến nghị, không bắt buộc)
python sim/joint_sim.py --csv /path/to/arms.csv

# 2. Convert sang gesture JSON
python csv_to_gesture.py --input /path/to/arms.csv --output recordings/arms.json

# 3. Đưa file lên robot — chọn 1 trong 2 cách
#    Cách A: kéo thả recordings/arms.json vào http://misa-k1.local:8081 (Web UI)
#    Cách B: scp trực tiếp
scp recordings/arms.json booster@misa-k1.local:/home/booster/gesture_json/
```

**Trước khi bấm Run — kiểm tra 3 điều kiện an toàn:**

| # | Điều kiện | Cách kiểm tra |
|---|-----------|---------------|
| 1 | Robot đang ở mode `kWalking`, không phải `kDamping` | Binary tự từ chối chạy nếu `kDamping` |
| 2 | Không có service `booster-gesture-joint` (live camera) đang active | Xung đột điều khiển tay sẽ bị chặn tự động |
| 3 | Service `booster-gesture-ui` đang chạy (nếu dùng Web UI) | `ssh booster@misa-k1.local "systemctl is-active booster-gesture-ui"` |

**Chạy replay:**
- **Qua Web UI** (khuyến nghị): bấm **Run** cạnh file — ramp-in 1.5s, tự động gửi Enter sau 4s, không cần thao tác gì thêm. Bấm **Stop** để dừng khẩn cấp bất kỳ lúc nào.
- **CLI trực tiếp trên robot** (khi cần debug không qua UI):
  ```bash
  ssh booster@misa-k1.local
  cd /home/booster/gesture_replay/build
  export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
  ./gesture_replay 127.0.0.1 /home/booster/gesture_json/arms.json
  ```
  Binary in `Press ENTER to start playback...` — phải bấm Enter thủ công (khác Web UI tự động bấm hộ).

**Lưu ý an toàn:** `gesture_replay.cpp` tự clamp góc theo `kArmLimits` hardcode riêng — không đọc `joint_limits.yaml`. Hai bộ giới hạn hiện khớp giá trị nhau nhưng không đồng bộ tự động; nếu một file bị sửa mà quên sửa file kia, trajectory preview mượt trong MuJoCo có thể không còn giống hệt lúc phát trên robot thật. Xem chi tiết đầy đủ ở [phần F](#f-preview--convert-csv-joint-angle-có-sẵn), [phần B](#b-chạy-gesture-replay-qua-web-ui) và [phần C](#c-chạy-gesture-replay-từ-command-line-trực-tiếp-trên-robot).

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

### B.2 Kích hoạt hệ thống

1. Bấm nút **⚡ Kích hoạt** — daemon khởi động, chụp vị trí arm hiện tại (θ_home), hiển thị `[READY]`
2. Trạng thái chuyển từ `not_activated` → `activating` → `idle` (🟢 Sẵn sàng)
3. Nút **Run** và **Home** chỉ sáng khi trạng thái là `idle`

### B.3 Phát gesture

1. Chọn file từ danh sách, bấm **Run ▸**
2. Phase 1 (1.5s): cubic spline từ vị trí hiện tại → frame đầu của gesture
3. Phase 2: playback gesture với velocity clamping
4. Phase 3 (1.5s): cubic spline từ frame cuối → θ_home (vị trí firmware gốc)
5. Kết thúc → về `idle`, sẵn sàng chạy tiếp hoặc về Home

### B.4 Về Home / Tắt

- Bấm **♲ Home** bất kỳ lúc nào khi idle — arm cubic-spline về θ_home
- Bấm **⏻ Tắt** để tắt daemon, trả quyền điều khiển arm về firmware
- **Stop ■** dừng playback đang chạy (SIGTERM → safety ramp-out)

**Điều kiện để chạy được:**
- Robot không ở chế độ `kDamping`
- Không có service `booster-gesture-joint` nào đang chạy (conflict detection tự động)
- File JSON hợp lệ (có 8 joint angles: `l/r_shoulder_pitch`, `l/r_shoulder_roll`, `l/r_elbow_pitch`, `l/r_elbow_yaw`)

### B.5 Flow chạy thực tế (GestureRunner)

```
1. Activate → spawn gesture_replay 127.0.0.1 (daemon mode, không cần file JSON)
2. Daemon chụp θ_home từ rt/low_state → in "[READY]"
3. Play <file> → "play <path>\n" qua stdin → "[DONE]" khi xong
4. Home → "home\n" qua stdin → "[HOME]" khi về xong
5. Deactivate → "stop\n" qua stdin → process exit
6. Mỗi stdout line → WebSocket broadcast đến UI
```

## C. Chạy Gesture Replay từ command line (trực tiếp trên robot)

### C.1 Daemon mode (khuyến nghị)

```bash
ssh booster@misa-k1.local
cd /home/booster/tdkhanh/gesture_replay/build
export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
./gesture_replay 127.0.0.1
# Sau khi thấy [READY], nhập lệnh:
#   play /home/booster/tdkhanh/gesture_json/ten_gesture.json
#   home
#   stop
```

### C.2 Flow của daemon

```
[INFO] Current mode: 3
[INFO] UpperBodyCustomControl(true) ret=0
[INFO] Waiting for joint state reading...
[INFO] theta_home snapshot: l_sh_p=0.308 l_sh_r=-1.416 ...
[READY]                            ← daemon sẵn sàng, chờ lệnh stdin

play /path/to/gesture.json:
  [INFO] Phase 1: cubic spline to start pose (1.5s)...
  [INFO] Phase 2: playing gesture...
  [INFO] Playback done.
  [INFO] Phase 3: releasing arm control (1.5s)...
  [DONE]                            ← về idle

home:
  [INFO] Home: cubic spline to theta_home (1.5s)...
  [HOME]                            ← về idle

stop:
  [INFO] Stop command received.
  [INFO] Daemon exiting.
  [INFO] UpperBodyCustomControl(false) — arm control returned to daemon.
```

Nếu robot ngã hoặc tay quá nóng giữa lúc phát, Phase 2 dừng sớm với log khác:

```
[SAFETY] Fall detected — aborting playback.
```
hoặc
```
[SAFETY] Arm motor overheat (>= 65C) — aborting playback.
```

Khi gặp 1 trong 2 dòng trên: binary bỏ qua bước hội tụ về frame cuối, ramp-out nhanh (0.5s thay vì 2.0s bình thường) **từ đúng vị trí tay đang đứng**, không kéo tay thêm về phía trajectory. Đây là hành vi an toàn chủ đích, không phải lỗi — xem thêm [mục 9-10 trong troubleshooting.md](troubleshooting.md#9-log-safety-fall-detected-binary-tự-dừng-vì-phát-hiện-ngã).

**Lưu ý khi đọc kết quả qua Web UI:** binary vẫn thoát với exit code 0 sau một lần dừng an toàn — Web UI có thể hiển thị trạng thái "done" dù thực chất tay vừa dừng vì ngã/quá nhiệt. Luôn kiểm tra tab log (dòng `[SAFETY]`) chứ không chỉ nhìn trạng thái, đặc biệt sau bất kỳ lần chạy nào kết thúc bất thường sớm hơn thời lượng gesture ghi trong file JSON.

### Các phase chi tiết

| Phase | Thời lượng | weight | Mô tả |
|-------|-----------|--------|-------|
| 1. Ramp-in | 1.5s | 0 → 0.5 | Từ từ chiếm quyền điều khiển tay, giữ nguyên vị trí frame đầu |
| — Chờ Enter | vô hạn | 0.5 | Đợi kỹ thuật viên xác nhận trước khi phát |
| 2. Playback | = duration gesture | 1.0 | Phát 50Hz: nội suy tuyến tính + feedforward velocity, mỗi bước clamp theo velocity limit (shoulder 1.5 rad/s, elbow 2.0 rad/s). Tự dừng sớm nếu phát hiện ngã hoặc tay quá 65°C — xem log `[SAFETY]` ở trên |
| — Converge | tối đa 4.0s (thường bỏ qua) | 1.0 | Nếu Phase 2 thoát sớm khi vị trí còn lag mục tiêu, tiếp tục clamp-step tới khi hội tụ về frame cuối trước khi ramp-out — tránh giật đột ngột. **Bị bỏ qua hoàn toàn** khi Phase 2 dừng vì `[SAFETY]` (ngã/quá nhiệt) — không kéo tay thêm về phía trajectory trong tình huống đó |
| 3. Ramp-out | 2s (0.5s nếu bấm Stop hoặc `[SAFETY]`) | → 0 | Trả quyền điều khiển về daemon. Bình thường ramp về vị trí frame cuối; nếu dừng vì `[SAFETY]` thì ramp ngay từ vị trí tay hiện tại, không phải frame cuối |

### Dừng khẩn cấp

- Bấm **Ctrl+C** tại terminal → binary nhận SIGINT, chạy Phase 3 rút gọn (0.5s)
- ScopeGuard RAII luôn chạy: `UpperBodyCustomControl(false)` + khôi phục mode cũ
- Tự động (không cần thao tác gì): phát hiện ngã (`rt/fall_down`) hoặc tay quá 65°C (`rt/low_state`) — binary tự dừng theo đúng cơ chế trên
- Lớp giám sát phụ trên `gesture_runner.py` (`FeedbackController`, poll mỗi 0.5s) độc lập gửi SIGTERM nếu phát hiện fault — chậm hơn 1 nhịp so với binary tự dừng, nhưng là lớp dự phòng thứ 2 và là nguồn duy nhất hiển thị lý do dừng lên Web UI (message `{"type": "error", "text": "[SAFETY] <fall_detected|overheat|torque_exceeded> — stopping."}`)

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

# Demo với chuyển động giả lập (không cần webcam)
python sim/joint_sim.py --demo

# Chạy với video file qua MediaPipe
python sim/joint_sim.py --input video.mp4
```

Yêu cầu: file `../../booster_assets/robots/K1/K1_22dof.xml` tồn tại.

## F. Preview / convert CSV joint-angle có sẵn

Dùng khi đã có trajectory 8-joint tính sẵn từ pipeline khác (ví dụ GMR retargeting) và muốn kiểm tra rồi phát lên robot — **không cần camera, không qua MediaPipe**.

### F.1 Định dạng CSV đầu vào

Header row bắt buộc đủ 9 cột (thứ tự tùy ý, thừa cột khác không sao):

```
t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw
```

- `t`: giây, phải tăng dần strictly theo từng dòng
- 8 cột góc: radian
- Giá trị NaN/Inf hoặc `t` không tăng dần → báo lỗi ngay, không xử lý ngầm
- Giá trị vượt giới hạn tự động clip về `urdf_min`/`urdf_max` (không dùng `safe_min`/`safe_max` — giới hạn đó chỉ để lọc nhiễu camera live, sẽ làm méo trajectory offline vốn đã mượt)

### F.2 Preview trong MuJoCo trước khi tin tưởng

```bash
python sim/joint_sim.py --csv path/to/arms.csv
```

Phát theo wall-clock đúng cột `t` trong file — tốc độ hiển thị khớp đúng tốc độ nguồn, không resample.

### F.3 Export sang gesture JSON để replay lên robot thật

```bash
python csv_to_gesture.py --input path/to/arms.csv --output recordings/arms.json
```

- `--output` có thể bỏ qua, mặc định ghi vào `recordings/<tên_file_input>.json` (thư mục `recordings/` cạnh `csv_to_gesture.py`, tự tạo nếu chưa có)
- Ghi đè im lặng nếu file output đã tồn tại
- In ra số frame + duration khi xong

### F.4 Replay lên robot — dùng lại đường có sẵn, không có gì mới

```bash
# Cách 1: kéo thả recordings/arms.json vào Web UI (xem phần B)
# Cách 2: copy thủ công rồi chạy CLI (xem phần C)
scp recordings/arms.json booster@misa-k1.local:/home/booster/gesture_json/
```

**Lưu ý quan trọng:** `gesture_replay.cpp` tự clamp lại theo `kArmLimits` hardcode riêng của nó khi load file — không đọc `joint_limits.yaml`. Hai bộ giới hạn hiện khớp nhau về giá trị, nhưng không đồng bộ tự động — nếu sau này ai đó sửa `joint_limits.yaml` mà quên sửa `kArmLimits` trong `gesture_replay.cpp`, trajectory preview mượt trong MuJoCo có thể không còn giống hệt khi phát trên robot thật cho từng khớp.

Tham khảo thêm: `gesture_joint/csv_loader.py`, `docs/superpowers/specs/2026-07-01-csv-arm-input-design.md`.

## G. Quản lý service systemd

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

## H. Cấu trúc file gesture JSON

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

`fps` = `frame_count / duration_s` (làm tròn), tính tự động khi export — không phải giá trị nhập tay.

File lưu tại: `/home/booster/gesture_json/` (ghi đè bằng biến môi trường `GESTURE_DIR`).

## I. Development (chạy trên máy dev)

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
