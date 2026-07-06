# Xử lý sự cố — Gesture Replay K1

## Lỗi thường gặp khi vận hành

### 1. "Arm control conflict: booster-gesture-joint.service is running"

**Nguyên nhân:** `booster-gesture-joint.service` (live gesture imitation) đang chiếm quyền điều khiển tay. Không thể chạy replay khi service này đang active.

**Xử lý:**
```bash
ssh booster@misa-k1.local
sudo systemctl stop booster-gesture-joint
```
Sau đó thử lại. Nhớ restart lại service này sau khi replay xong nếu cần.

---

### 2. "[ERROR] Robot is in kDamping — cannot proceed safely"

**Nguyên nhân:** Robot đang ở chế độ `kDamping` (tắt động cơ, tay thả lỏng). Binary từ chối chạy vì không an toàn.

**Xử lý:** Chuyển robot sang chế độ `kWalking`:
- Dùng app điều khiển chính của K1 để switch sang Walking mode
- Hoặc gọi SDK API `ChangeMode(kWalking)` từ một script khác
- Kiểm tra lại bằng cách chạy binary — nó sẽ tự báo mode hiện tại

---

### 3. "Already running" (HTTP 409 khi bấm Run trên Web UI)

**Nguyên nhân:** Một gesture khác đang được phát. `GestureRunner` chỉ cho phép 1 process chạy tại một thời điểm.

**Xử lý:**
- Đợi gesture hiện tại kết thúc
- Hoặc bấm **Stop** để dừng gesture đang chạy, sau đó bấm Run lại

---

### 4. "Process exited with code N" — binary crash

**Nguyên nhân:** Binary `gesture_replay` thoát với mã lỗi khác 0. Nguyên nhân phổ biến:
- `LD_LIBRARY_PATH` không được set đúng → crash ngay khi start
- File JSON sai format → `throw std::runtime_error("Cannot open: ...")`
- Mất kết nối DDS → crash trong Phase 2

**Xử lý:**

Kiểm tra log trong Web UI (tab log hiển thị real-time) hoặc chạy thủ công:
```bash
ssh booster@misa-k1.local
cd /home/booster/gesture_replay/build
export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
./gesture_replay 127.0.0.1 /home/booster/gesture_json/ten_file.json
```
Xem output trực tiếp để biết lỗi cụ thể.

---

### 5. `booster-gesture-ui` service không start được

**Kiểm tra:**
```bash
ssh booster@misa-k1.local
systemctl status booster-gesture-ui
journalctl -u booster-gesture-ui -n 30
```

**Nguyên nhân phổ biến:**

| Triệu chứng | Nguyên nhân | Xử lý |
|-------------|-------------|-------|
| `ImportError: No module named 'fastapi'` | Thiếu Python deps | `pip install --user fastapi uvicorn[standard] websockets` |
| `ModuleNotFoundError` về ROS2 | Chưa source ROS2 setup | Kiểm tra `ExecStart` trong service file |
| `Permission denied: /home/booster/gesture_json/` | Thư mục không tồn tại + không có quyền tạo | `mkdir -p /home/booster/gesture_json && chown booster:booster /home/booster/gesture_json` |
| `Address already in use :8081` | Process cũ chưa tắt hoàn toàn | `sudo pkill -f "python3 main.py"` rồi restart |

---

### 6. Web UI không load được (trang trắng)

**Nguyên nhân:** Frontend build fail — `static/` thiếu file `index.html` hoặc assets.

**Xử lý:**
```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/frontend
npm install
npm run build
# Kiểm tra static/ đã có index.html và assets/
ls ../static/
```
Sau đó deploy lại hoặc sync thủ công `static/` lên robot.

---

### 7. Build C++ thất bại trên robot

**Triệu chứng:** `cmake ..` hoặc `make` báo lỗi.

| Lỗi | Xử lý |
|-----|-------|
| `SDK_HOME not found` | Kiểm tra `/home/booster/booster_robotics_sdk/include` tồn tại. Nếu SDK ở vị trí khác, sửa `SDK_HOME` trong `CMakeLists.txt` |
| `cannot find -lbooster_robotics_sdk` | Thiếu SDK lib. Kiểm tra `/home/booster/booster_robotics_sdk/lib/aarch64/libbooster_robotics_sdk.a` |
| `cannot find -lfastrtps` | Thiếu Fast-DDS. Cài: `sudo apt install libfastrtps-dev` |
| `cannot find -lfoonathan_memory-0.7.3` | Thiếu foonathan_memory. Cài hoặc kiểm tra phiên bản trong SDK |

---

### 8. Robot không phản hồi sau khi replay kết thúc

**Nguyên nhân:** ScopeGuard không chạy (crash nghiêm trọng trước khi destructor được gọi).

**Xử lý khẩn cấp:**
```bash
ssh booster@misa-k1.local
# Khởi động lại daemon điều khiển chính của robot
sudo systemctl restart <booster-daemon-service>
```
Binary được thiết kế với RAII `ScopeGuard` nên trường hợp này hiếm xảy ra. Nếu gặp thường xuyên, kiểm tra kernel log (`dmesg`) xem binary có bị OOM-kill không.

---

### 9. Log `[SAFETY] Fall detected` — binary tự dừng vì phát hiện ngã

**Đây KHÔNG phải lỗi/crash** — là hành vi an toàn chủ đích. Binary subscribe trực tiếp `rt/fall_down` (DDS), tự phát hiện robot đang ngã (`fall_down_state` = IS_FALLING hoặc HAS_FALLEN) và dừng playback ngay trong vòng lặp 50Hz, không đợi bất kỳ process nào khác can thiệp.

**Nhận biết:** log có dòng `[SAFETY] Fall detected — aborting playback.` Binary vẫn thoát với exit code 0 — Web UI có thể hiển thị "done" như bình thường, **không tự động báo đây là lỗi**. Luôn kiểm tra tab log, không chỉ nhìn trạng thái.

**Xử lý:**
1. Kiểm tra robot có thật sự ngã/mất thăng bằng không — đây là ưu tiên hàng đầu, không phải xử lý phần mềm.
2. Sau khi robot ổn định lại (đứng vững, `fall_down_state` về IS_READY), có thể chạy lại gesture bình thường — không cần restart service hay build lại binary.
3. Nếu log này xuất hiện mà robot **không** thật sự ngã (false positive), kiểm tra kết nối DDS tới `rt/fall_down` và báo lại cho đội phát triển — đây là dấu hiệu cảm biến hoặc topic có vấn đề, không phải hành vi mong đợi.

---

### 10. Log `[SAFETY] Arm motor overheat` — binary tự dừng vì tay quá nhiệt

**Cũng là hành vi an toàn chủ đích**, không phải crash. Binary subscribe `rt/low_state`, kiểm tra nhiệt độ 8 motor tay (index 2-9) mỗi lần nhận state — nếu bất kỳ motor nào ≥ 65°C, dừng playback ngay.

**Nhận biết:** log có dòng `[SAFETY] Arm motor overheat (>= 65C) — aborting playback.` Giống mục 9: exit code vẫn là 0, phải xem log để biết lý do thật.

**Xử lý:**
1. Để tay robot nghỉ, hạ nhiệt trước khi chạy gesture tiếp theo — không cố chạy lại ngay lập tức.
2. Nếu tình trạng quá nhiệt lặp lại thường xuyên trong buổi demo ngắn, cân nhắc gesture đang chạy có đòi hỏi vận động liên tục quá mức không (kiểm tra `duration_s` và mật độ chuyển động trong file JSON).
3. Ngưỡng 65°C khớp `rules/gesture-safety.md` (`GESTURE_TEMP_STOP`) — không tự ý nâng ngưỡng này khi vận hành.

---

### 11. Web UI báo "done" nhưng thực chất gesture bị dừng vì an toàn

**Nguyên nhân:** cả mục 9 và mục 10 đều khiến binary thoát với exit code 0 (bình thường) — hiện tại chưa có exit code riêng cho trường hợp dừng vì an toàn, nên `gesture_runner.py` không phân biệt được "hoàn thành trọn vẹn" với "bị dừng giữa chừng vì ngã/quá nhiệt" chỉ qua status.

**Cách phát hiện đúng:** so sánh thời gian chạy thực tế với `duration_s` trong file JSON đã upload — nếu gesture kết thúc sớm hơn đáng kể, hoặc tab log có dòng `[SAFETY]`, đó là dấu hiệu chắc chắn của mục 9/10, không phải hoàn thành bình thường.

**Lớp giám sát phụ (`FeedbackController`) trên `gesture_runner.py`:** poll mỗi 0.5s, nếu phát hiện fault sẽ tự gửi lệnh dừng + emit message lỗi rõ ràng lên Web UI (`[SAFETY] fall_detected — stopping.`, `[SAFETY] overheat — stopping.`, hoặc `[SAFETY] torque_exceeded — stopping.`) — lớp này chậm hơn binary tự dừng khoảng nửa giây nhưng là nơi duy nhất hiển thị lý do rõ ràng trên UI thay vì chỉ có trong log thô.

---

## Kiểm tra nhanh trước khi chạy demo

Trước mỗi buổi demo, chạy checklist này trên robot:

```bash
# 1. Robot mode — phải là kWalking (không phải kDamping)
#    (kiểm tra qua app hoặc đèn LED trên robot)

# 2. Service đang chạy
ssh booster@misa-k1.local "systemctl is-active booster-gesture-ui"
# Output: active

# 3. Không có conflict
ssh booster@misa-k1.local "systemctl is-active booster-gesture-joint"
# Output: inactive (hoặc failed)

# 4. Binary tồn tại và executable
ssh booster@misa-k1.local "test -x /home/booster/gesture_replay/build/gesture_replay && echo OK"

# 5. Thư mục gesture_json có ít nhất 1 file
ssh booster@misa-k1.local "ls /home/booster/gesture_json/*.json | head -5"

# 6. Web UI respond
curl -s http://misa-k1.local:8081/api/status | head -100
```
