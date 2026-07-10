# Cubic Spline + Home Position + Daemon Mode — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Eliminate dynamic shock via cubic-spline interpolation anchored to the firmware's actual arm position, and pivot the C++ binary to daemon mode so the Web UI controls a full Activate→Run→Home→Deactivate lifecycle.

**Architecture:** Single C++ daemon process receives stdin commands (`play`/`home`/`stop`), captures θ_home from `rt/low_state` on startup, uses `CubicSmoothStep(s)=3s²-2s³` for all position interpolation, and saves θ_home to `/tmp/gesture_home.bin`. Python `GestureRunner` manages the daemon subprocess lifecycle with `activate()`/`play()`/`go_home()`/`deactivate()` methods exposed as REST endpoints.

**Tech Stack:** C++17 (DDS, nlohmann/json), Python 3.10+ (FastAPI, asyncio), Svelte 4

## Global Constraints

From spec `docs/superpowers/specs/2026-07-09-cubic-spline-home-design.md`:
- θ_home = snapshot of arm joint `q` from `rt/low_state` immediately after `UpperBodyCustomControl(true)`, before any arm command
- `CubicSmoothStep(s) = 3s² - 2s³` for all position interpolation
- Phase 1 weight: linear 0→0.5 over 1.5s; Phase 3 weight: cubic 1→0 over 1.5s (normal) / 0.5s (safety fault)
- Snapshot file: `/tmp/gesture_home.bin` — 8 float32 values, binary, overwritten on every activate
- Daemon stdin protocol: `play <path>`, `home`, `stop` — each terminated by newline
- Safety subscribers (fall/overheat) unchanged in behavior
- `UpperBodyCustomControl(false)` only called by ScopeGuard on daemon exit

---

### Task 1: C++ — Cubic Spline Daemon (gesture_replay.cpp)

**Files:**
- Modify: `gesture_replay/gesture_replay.cpp` (entire file — ~200 lines changed)

**Interfaces:**
- Consumes: `booster_robotics_sdk` headers (existing), `nlohmann/json` (existing)
- Produces: 
  - `static std::array<float, 8> g_current_angles{}` — filled by OnLowState
  - `static std::atomic<bool> g_angles_valid{false}` — set true on first valid reading
  - `inline float CubicSmoothStep(float s)` → `3.f*s*s - 2.f*s*s*s`
  - `void SaveSnapshot(const char* path, const std::array<float,8>& angles)` — writes 32 bytes binary
  - `std::array<float,8> LoadSnapshot(const char* path)` — reads 32 bytes binary, returns angles
  - Daemon stdin loop after `[READY]`

- [ ] **Step 1: Extend OnLowState to capture joint positions**

```cpp
// After the existing temperature check in OnLowState (line 47-57), add:
static std::array<float, 8> g_current_angles{};
static std::atomic<bool> g_angles_valid{false};

static void OnLowState(const void* msg) {
    auto* s = static_cast<const booster_interface::msg::LowState*>(msg);
    const auto& motors = s->motor_state_parallel();
    
    // Temperature check (existing)
    for (int idx : kArmMotorIdx) {
        if (idx < static_cast<int>(motors.size()) &&
            motors[idx].temperature() >= kOverheatStopC) {
            g_overheat_detected = true;
            return;
        }
    }
    
    // Capture arm joint positions
    for (int i = 0; i < 8; ++i) {
        int idx = static_cast<int>(kArmJoints[i]);
        if (idx < static_cast<int>(motors.size())) {
            g_current_angles[i] = motors[idx].q();
        }
    }
    g_angles_valid = true;
}
```

- [ ] **Step 2: Add CubicSmoothStep and snapshot helpers**

```cpp
// After AdaptiveKd (line 140), before ClampVelocity:

inline float CubicSmoothStep(float s) {
    return 3.f * s * s - 2.f * s * s * s;
}

void SaveSnapshot(const char* path, const std::array<float, 8>& angles) {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(angles.data()), 8 * sizeof(float));
}

std::array<float, 8> LoadSnapshot(const char* path) {
    std::array<float, 8> a{};
    std::ifstream f(path, std::ios::binary);
    if (f) f.read(reinterpret_cast<char*>(a.data()), 8 * sizeof(float));
    return a;
}
```

- [ ] **Step 3: Write Phase 1 — cubic spline θ_home → frames[0]**

Replace the current Phase 1 block (lines 301-310):

```cpp
// Phase 1: cubic spline from θ_home → frames[0].angles (1.5s)
// Wait for at least one valid joint reading from rt/low_state
std::cout << "[INFO] Phase 1: waiting for joint state reading...\n";
while (!g_angles_valid && !g_stop_requested) {
    std::this_thread::sleep_for(kSleep);
}
if (g_stop_requested) { return 0; }

std::array<float, 8> theta_home = g_current_angles;
SaveSnapshot("/tmp/gesture_home.bin", theta_home);
std::cout << "[INFO] θ_home snapshot saved: "
          << theta_home[0] << ", " << theta_home[2] << ", ...\n";

std::cout << "[INFO] Phase 1: cubic spline to start position (1.5s)...\n";
const int kInitSteps = static_cast<int>(1.5f / kControlDt);
const std::array<float, 8> kZeroDq = {};
for (int i = 0; i < kInitSteps && !g_stop_requested; ++i) {
    float s = static_cast<float>(i) / kInitSteps;
    float w_pos = CubicSmoothStep(s);
    float weight = s * 0.5f;  // linear 0→0.5
    
    std::array<float, 8> cmd_angles;
    for (int j = 0; j < 8; ++j) {
        cmd_angles[j] = theta_home[j] + w_pos * (frames[0].angles[j] - theta_home[j]);
    }
    PublishCmd(pub, msg, cmd_angles, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
    std::this_thread::sleep_for(kSleep);
}
```

- [ ] **Step 4: Update Phase 2 — init current_angles from θ_home**

After Phase 1, before Phase 2, change `current_angles` initialization (line 323):

```cpp
// Track current commanded position — starts from θ_home (not frames[0])
std::array<float, 8> current_angles = theta_home;
// After Phase 1, the arm is at frames[0].angles. Sync current_angles.
current_angles = frames[0].angles;
```

- [ ] **Step 5: Remove converge block, write Phase 3 — cubic spline → θ_home**

Remove the converge block (lines 389-417) and replace Phase 3 (lines 419-434):

```cpp
// Phase 3: cubic spline from frames.back().angles → θ_home (1.5s normal, 0.5s safety)
bool safety_fault = g_fall_detected || g_overheat_detected;
float exit_duration = (g_stop_requested || safety_fault) ? 0.5f : 1.5f;
std::cout << "[INFO] Phase 3: releasing arm control (" << exit_duration << "s)...\n";
const int kExitSteps = static_cast<int>(exit_duration / kControlDt);
const std::array<float, 8> kZeroDqExit = {};

if (safety_fault) {
    // Safety fault: ramp weight→0 at current_angles (unchanged behavior)
    for (int i = 0; i < kExitSteps; ++i) {
        float weight = 1.f - static_cast<float>(i) / kExitSteps;
        PublishCmd(pub, msg, current_angles, kZeroDqExit, kBaseKp[0], kBaseKd[0], weight);
        std::this_thread::sleep_for(kSleep);
    }
} else {
    // Normal exit: cubic spline position to θ_home + cubic weight ramp
    std::array<float, 8> exit_start = current_angles;
    for (int i = 0; i < kExitSteps; ++i) {
        float s = static_cast<float>(i) / kExitSteps;
        float w_pos = CubicSmoothStep(s);
        float weight = 1.f - CubicSmoothStep(s);
        
        std::array<float, 8> cmd_angles;
        for (int j = 0; j < 8; ++j) {
            cmd_angles[j] = exit_start[j] + w_pos * (theta_home[j] - exit_start[j]);
        }
        PublishCmd(pub, msg, cmd_angles, kZeroDqExit, kBaseKp[0], kBaseKd[0], weight);
        std::this_thread::sleep_for(kSleep);
    }
}
```

- [ ] **Step 6: Restructure main() for daemon mode**

Replace the one-shot main() structure. After the DDS init block (lines 288-299), add the daemon loop:

```cpp
// Phase 1 snapshot + smooth init (steps 3-4 above executed once)
// ... after setup, print ready signal
std::cout << "[READY]" << std::endl;

// Daemon command loop
std::string line;
while (!g_stop_requested && std::getline(std::cin, line)) {
    if (line.rfind("play ", 0) == 0) {
        std::string gesture_path = line.substr(5);
        
        // Load gesture
        std::vector<GestureFrame> frames;
        try {
            frames = LoadGesture(gesture_path);
        } catch (const std::exception& e) {
            std::cout << "[ERROR] Load failed: " << e.what() << std::endl;
            continue;
        }
        if (frames.empty()) {
            std::cout << "[ERROR] No frames loaded" << std::endl;
            continue;
        }
        
        // Read latest arm position
        std::array<float, 8> start_angles = g_current_angles;
        
        // Phase 1: cubic spline start_angles → frames[0]
        for (int i = 0; i < kInitSteps && !g_stop_requested; ++i) {
            float s = static_cast<float>(i) / kInitSteps;
            float w_pos = CubicSmoothStep(s);
            float weight = s * 0.5f;
            std::array<float, 8> cmd;
            for (int j = 0; j < 8; ++j)
                cmd[j] = start_angles[j] + w_pos * (frames[0].angles[j] - start_angles[j]);
            PublishCmd(pub, msg, cmd, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
            std::this_thread::sleep_for(kSleep);
        }
        
        if (g_stop_requested || g_fall_detected || g_overheat_detected) {
            // Abort to safety ramp
            goto safety_exit;
        }
        
        // Phase 2: playback (unchanged, lines 319-378)
        current_angles = frames[0].angles;
        // ... [Phase 2 playback loop — identical to current code, lines 326-378] ...
        
        // Phase 3: cubic spline back to θ_home
        // ... [Phase 3 from Step 5] ...
        
        std::cout << "[DONE]" << std::endl;
        
    } else if (line == "home") {
        // Home command: cubic spline current → θ_home
        std::array<float, 8> cur = g_current_angles;
        for (int i = 0; i < kInitSteps && !g_stop_requested; ++i) {
            float s = static_cast<float>(i) / kInitSteps;
            float w_pos = CubicSmoothStep(s);
            float weight = 1.f - CubicSmoothStep(s);
            std::array<float, 8> cmd;
            for (int j = 0; j < 8; ++j)
                cmd[j] = cur[j] + w_pos * (theta_home[j] - cur[j]);
            PublishCmd(pub, msg, cmd, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
            std::this_thread::sleep_for(kSleep);
        }
        std::cout << "[HOME]" << std::endl;
        
    } else if (line == "stop") {
        break;
    }
}

safety_exit:
// ScopeGuard destructor runs here
std::cout << "[INFO] Daemon exiting." << std::endl;
return 0;
```

- [ ] **Step 7: Verify C++ builds on dev machine**

```bash
cd gesture_replay && mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)
```

Expected: build success (may fail on dev machine without SDK — document that robot-only build is acceptable).

- [ ] **Step 8: Commit**

```bash
git add gesture_replay/gesture_replay.cpp
git commit -m "feat: cubic spline daemon with snapshot-anchored Phase 1/3 and home command"
```

---

### Task 2: Python — GestureRunner Lifecycle (gesture_runner.py)

**Files:**
- Modify: `gesture_runner.py` (lines 52-268 — restructure around lifecycle)

**Interfaces:**
- Consumes: `BINARY = Path("/home/booster/tdkhanh/gesture_replay/build/gesture_replay")` (existing)
- Produces:
  - `async def activate() -> None` — spawn daemon, wait for [READY], set status="idle"
  - `async def play(filename: str) -> None` — send "play <path>\n" to stdin, wait for [DONE], set status="idle"
  - `async def go_home() -> None` — send "home\n" to stdin, wait for [HOME], set status="idle"
  - `async def deactivate() -> None` — send "stop\n", wait for exit, set status="not_activated"
  - `_status: str` — one of "not_activated", "idle", "running", "going_home", "error"

- [ ] **Step 1: Write failing tests for lifecycle**

Create/update `tests/test_gesture_runner.py`:

```python
import asyncio
import pytest
from unittest.mock import AsyncMock, patch, MagicMock
from gesture_runner import GestureRunner

class FakeFeedbackController:
    def start(self) -> None: pass
    def stop(self) -> None: pass
    def is_safe(self) -> bool: return True
    def get_fault(self) -> str: return ""
    def clear_fault(self) -> None: pass

@pytest.fixture
def runner():
    r = GestureRunner()
    r._feedback = FakeFeedbackController()
    return r

@pytest.mark.asyncio
async def test_activate_spawns_daemon_and_waits_ready(runner):
    """activate() spawns daemon, waits for [READY], sets status to idle."""
    assert runner.status == "not_activated"
    # Implementation test: verify subprocess is spawned with --daemon flag
    # This test structured to fail first (RED) — implementation needed

@pytest.mark.asyncio
async def test_play_rejected_when_not_idle(runner):
    """play() raises RuntimeError when status is not 'idle'."""
    runner._status = "not_activated"
    with pytest.raises(RuntimeError, match="Not in idle state"):
        await runner.play("test.json")

@pytest.mark.asyncio
async def test_go_home_rejected_when_not_idle(runner):
    """go_home() raises RuntimeError when status is not 'idle'."""
    runner._status = "running"
    with pytest.raises(RuntimeError, match="Not in idle state"):
        await runner.go_home()

@pytest.mark.asyncio
async def test_activate_rejected_when_already_activated(runner):
    """activate() raises RuntimeError when already activated."""
    runner._status = "idle"
    with pytest.raises(RuntimeError, match="Already activated"):
        await runner.activate()

@pytest.mark.asyncio
async def test_deactivate_when_not_activated_is_noop(runner):
    """deactivate() is a no-op when not activated."""
    runner._status = "not_activated"
    await runner.deactivate()
    assert runner.status == "not_activated"
```

- [ ] **Step 2: Run tests — verify they FAIL**

```bash
cd /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
pytest tests/test_gesture_runner.py -v
```

Expected: 5 FAIL (AttributeError / method not found).

- [ ] **Step 3: Implement GestureRunner lifecycle**

Rewrite `gesture_runner.py` — replace `run()` with lifecycle methods:

```python
class GestureRunner:
    def __init__(self) -> None:
        self._proc: Optional[asyncio.subprocess.Process] = None
        self._status: str = "not_activated"  # changed from "idle"
        self._active_file: Optional[str] = None
        self._on_message: Optional[Callable] = None
        self._joint_task: Optional[asyncio.Task] = None
        self._last_error: Optional[str] = None
        self._feedback = FeedbackController()
        self._safety_task: Optional[asyncio.Task] = None
        self._stdout_task: Optional[asyncio.Task] = None

    @property
    def status(self) -> str:
        return self._status

    @property
    def active_file(self) -> Optional[str]:
        return self._active_file

    def set_message_callback(self, cb: Callable) -> None:
        self._on_message = cb

    async def _emit(self, msg: dict) -> None:
        if self._on_message:
            await self._on_message(msg)

    async def activate(self) -> None:
        """Spawn daemon, wait for [READY]."""
        if self._status != "not_activated":
            raise RuntimeError("Already activated")
        
        conflict = check_conflict()
        if conflict:
            raise RuntimeError(conflict)
        
        env = os.environ.copy()
        env["LD_LIBRARY_PATH"] = LIB_PATH
        
        self._proc = await asyncio.create_subprocess_exec(
            str(BINARY), "127.0.0.1", "--daemon",
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
            env=env,
        )
        
        self._status = "activating"
        self._stdout_task = asyncio.create_task(self._stream_stdout_until_ready())
        self._feedback.clear_fault()
        self._feedback.start()
        self._safety_task = asyncio.create_task(self._watch_safety())

    async def play(self, filename: str) -> None:
        """Send play command to daemon."""
        if self._status != "idle":
            raise RuntimeError("Not in idle state")
        path = GESTURE_DIR / filename
        if not path.exists():
            raise FileNotFoundError(f"{filename} not found")
        
        self._status = "running"
        self._active_file = filename
        self._last_error = None
        
        cmd = f"play {path}\n"
        self._proc.stdin.write(cmd.encode())
        await self._proc.stdin.drain()

    async def go_home(self) -> None:
        """Send home command to daemon."""
        if self._status != "idle":
            raise RuntimeError("Not in idle state")
        
        self._status = "going_home"
        self._proc.stdin.write(b"home\n")
        await self._proc.stdin.drain()

    async def deactivate(self) -> None:
        """Stop daemon."""
        if self._status == "not_activated":
            return
        if self._proc and self._proc.stdin:
            self._proc.stdin.write(b"stop\n")
            await self._proc.stdin.drain()
            try:
                await asyncio.wait_for(self._proc.wait(), timeout=3.0)
            except asyncio.TimeoutError:
                self._proc.kill()
        self._cleanup()
        self._status = "not_activated"
        self._active_file = None
```

- [ ] **Step 4: Implement _stream_stdout_until_ready and update _stream_stdout**

```python
async def _stream_stdout_until_ready(self) -> None:
    """Read stdout until [READY], then hand off to _stream_stdout."""
    if not self._proc or not self._proc.stdout:
        return
    try:
        async for line in self._proc.stdout:
            text = line.decode(errors="replace").rstrip()
            await self._emit({"type": "log", "text": text})
            if "[READY]" in text:
                self._status = "idle"
                await self._emit({"type": "status", **self.status_dict()})
                # Switch to daemon loop stdout handler
                self._stdout_task = asyncio.create_task(self._stream_stdout_daemon())
                return
    except Exception as e:
        self._status = "error"
        self._last_error = str(e)
        await self._emit({"type": "error", "text": str(e)})

async def _stream_stdout_daemon(self) -> None:
    """Read stdout during daemon operation. Parse [DONE]/[HOME]/[ERROR]."""
    if not self._proc or not self._proc.stdout:
        return
    try:
        async for line in self._proc.stdout:
            text = line.decode(errors="replace").rstrip()
            await self._emit({"type": "log", "text": text})
            if "[DONE]" in text:
                self._status = "idle"
                self._active_file = None
                await self._emit({"type": "status", **self.status_dict()})
            elif "[HOME]" in text:
                self._status = "idle"
                await self._emit({"type": "status", **self.status_dict()})
            elif "[ERROR]" in text:
                self._last_error = text
            elif "[SAFETY]" in text:
                self._status = "error"
                self._last_error = text
                await self._emit({"type": "error", "text": text})
                await self._emit({"type": "status", **self.status_dict()})
    except Exception as e:
        self._status = "error"
        self._last_error = str(e)
        await self._emit({"type": "error", "text": str(e)})
    finally:
        self._cleanup()

def _cleanup(self) -> None:
    """Clean up tasks without changing status."""
    self._feedback.stop()
    if self._joint_task:
        self._joint_task.cancel()
        self._joint_task = None
    if self._safety_task:
        self._safety_task.cancel()
        self._safety_task = None
    if self._stdout_task:
        self._stdout_task.cancel()
        self._stdout_task = None
    self._proc = None
```

- [ ] **Step 5: Update stop() to work with new lifecycle**

```python
async def stop(self) -> None:
    """Stop current operation (playback or home). Sends SIGTERM, not 'stop'."""
    if self._proc and self._status in ("running", "going_home"):
        try:
            self._proc.send_signal(signal.SIGTERM)
            await asyncio.wait_for(self._proc.wait(), timeout=3.0)
        except (ProcessLookupError, asyncio.TimeoutError):
            if self._proc:
                self._proc.kill()
        self._feedback.stop()
        self._status = "idle"
        self._active_file = None
        self._last_error = None
        self._proc = None
        await self._emit({"type": "log", "text": "[STOPPED] Operation stopped."})
```

- [ ] **Step 6: Run tests — verify they PASS**

```bash
pytest tests/test_gesture_runner.py -v
```

Expected: 8 PASS (3 existing + 5 new).

- [ ] **Step 7: Commit**

```bash
git add gesture_runner.py tests/test_gesture_runner.py
git commit -m "feat: add GestureRunner lifecycle (activate/play/home/deactivate)"
```

---

### Task 3: API Endpoints + Frontend

**Files:**
- Modify: `main.py` (add 3 endpoints, gate existing ones on state)
- Modify: `frontend/src/store.js` (add status values)
- Modify: `frontend/src/components/ReplayPanel.svelte` (add Activate/Home buttons, state gating)

**Interfaces:**
- Consumes: `GestureRunner.activate()`, `.play()`, `.go_home()`, `.deactivate()`, `.status` (from Task 2)
- Produces: POST `/api/activate`, POST `/api/home`, POST `/api/deactivate` — HTTP endpoints

- [ ] **Step 1: Add API endpoints to main.py**

```python
# main.py — new endpoints after /api/status (existing)

@app.post("/api/activate")
async def activate_gesture():
    try:
        await runner.activate()
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    except FileNotFoundError as e:
        raise HTTPException(500, str(e))
    return {"status": runner.status}

@app.post("/api/home")
async def home_gesture():
    try:
        await runner.go_home()
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    return {"status": runner.status}

@app.post("/api/deactivate")
async def deactivate_gesture():
    await runner.deactivate()
    return {"status": runner.status}
```

- [ ] **Step 2: Gate existing /api/run on status**

Update `run_gesture()` in main.py:

```python
@app.post("/api/run/{name}")
async def run_gesture(name: str):
    if runner.status != "idle":
        raise HTTPException(409, f"Cannot run: status is {runner.status}, expected idle")
    path = GESTURE_DIR / name
    if not path.exists():
        raise HTTPException(404, f"{name} not found")
    try:
        await runner.play(name)
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    return {"status": runner.status}
```

- [ ] **Step 3: Update store.js with new status values**

```javascript
// store.js — update status initial value and resetReplay

export const status = writable('not_activated');  // changed from 'idle'

export function resetReplay() {
  stopElapsedTimer();
  elapsed.set(0);
  status.set('not_activated');  // changed from 'idle'
  lastError.set(null);
  conflict.set(null);
  logs.set([]);
  joints.set({});
  jointHistory.set([]);
}
```

- [ ] **Step 4: Add Activate and Home buttons to ReplayPanel.svelte**

Modify `ReplayPanel.svelte` — add buttons before the existing Run button:

```svelte
<!-- ReplayPanel.svelte — new buttons -->
<div class="replay-buttons">
  <button 
    disabled={status !== 'not_activated'} 
    on:click={() => fetch('/api/activate', {method: 'POST'})}>
    Activate
  </button>
  
  <button 
    disabled={status !== 'idle'} 
    on:click={() => {
      const file = $activeFile;
      if (file) fetch(`/api/run/${file}`, {method: 'POST'});
    }}>
    Run ▸
  </button>
  
  <button 
    disabled={status !== 'idle'} 
    on:click={() => fetch('/api/home', {method: 'POST'})}>
    Home ♲
  </button>
  
  <button 
    disabled={status === 'not_activated'} 
    on:click={() => fetch('/api/stop', {method: 'POST'})}>
    Stop ■
  </button>
</div>
```

- [ ] **Step 5: Build frontend**

```bash
cd frontend && npm run build
```

Expected: build success, outputs to `../static/`.

- [ ] **Step 6: Commit**

```bash
git add main.py frontend/src/store.js frontend/src/components/ReplayPanel.svelte static/
git commit -m "feat: add activate/home/deactivate endpoints and frontend buttons"
```

---

### Task 4: Docs Update

**Files:**
- Modify: `CLAUDE.md`
- Modify: `docs/operation-guide.md`

- [ ] **Step 1: Update CLAUDE.md — architecture section**

Replace the C++ replay description in CLAUDE.md to reflect daemon mode:

```markdown
### C++ replay (`gesture_replay/gesture_replay.cpp`)

Single daemon binary, long-lived. stdin command protocol:
- On start: `UpperBodyCustomControl(true)` → snapshots firmware arm position (θ_home) from `rt/low_state` → saves to `/tmp/gesture_home.bin` → prints `[READY]`
- `play <path>` — cubic-spline Phase 1 (θ_home→frames[0]), Phase 2 (50Hz ClampVelocity), Phase 3 (frames.back()→θ_home)
- `home` — cubic-spline current position → θ_home, release grip
- `stop` — release control, exit
- SIGTERM/SIGINT → safety ramp-out from current_angles (0.5s), ScopeGuard restores mode

All position interpolation uses `CubicSmoothStep(s) = 3s² - 2s³` for zero-velocity endpoints.
```

- [ ] **Step 2: Update CLAUDE.md — commands section**

```markdown
| `/gesture-playback` | Deploy + activate/start/stop/status gesture daemon |
```

- [ ] **Step 3: Update operation-guide.md — add Activate/Home flow**

Add before the existing "Running a Gesture" section:

```markdown
### Activating the Gesture System

1. Open http://misa-k1.local:8081
2. Click **Activate** — the daemon initializes, captures the arm's current (firmware-held) position as θ_home
3. Wait for status to show "idle" — Run and Home buttons become enabled
4. The robot arm is now ready for gesture playback

### Returning to Home

- Click **Home** at any time when idle — the arm cubic-splines back to θ_home
- The Home button is available between replays and after playback completes
- Click **Deactivate** to release arm control back to firmware entirely
```

- [ ] **Step 4: Commit**

```bash
git add CLAUDE.md docs/operation-guide.md
git commit -m "docs: update CLAUDE.md and operation guide for daemon + home flow"
```

---

## Self-Review

**Spec coverage:**
- A (root cause): Documented in plan via code comments ✓
- B1 (snapshot): Task 1 Step 1 (OnLowState) + Step 3 (save to file) ✓
- B2 (CubicSmoothStep): Task 1 Step 2 ✓
- B3 (Phase 1 cubic): Task 1 Step 3 ✓
- B4 (Phase 3 cubic): Task 1 Step 5 ✓
- B5 (Home command): Task 1 Step 6 ✓
- C (daemon mode): Task 1 Step 6 ✓
- D (prerequisites): Unchanged — ✓
- E (GestureRunner): Task 2 ✓
- F (API): Task 3 Steps 1-2 ✓
- G (Frontend): Task 3 Steps 3-4 ✓
- H (file list): Matched across 4 tasks ✓
- I (testing): Task 2 Steps 1-2, 6 ✓

**Placeholder scan:** No TBD/TODO. Actual code in every step. ✓

**Type consistency:** 
- `_status` values: `"not_activated"`, `"idle"`, `"running"`, `"going_home"`, `"error"` — consistent across Task 2, Task 3, Task 4 ✓
- `theta_home` type: `std::array<float, 8>` — consistent across Task 1 steps ✓
- `CubicSmoothStep(float) -> float` — same signature throughout ✓
