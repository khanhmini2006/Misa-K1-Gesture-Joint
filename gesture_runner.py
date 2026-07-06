# gesture-ui/server/gesture_runner.py
"""Manages one gesture_replay subprocess at a time + joint angle subscriber."""
from __future__ import annotations
import asyncio
import os
import signal
import subprocess
from pathlib import Path
from typing import Callable, Optional

try:
    from gesture_joint.feedback_controller import FeedbackController
except ImportError:
    # Robot doesn't have the gesture_joint package deployed — only
    # gesture_runner.py itself is rsynced. The C++ binary already has
    # its own in-process fall/overheat detection (primary safety layer);
    # this Python-side monitor is secondary and degrades gracefully to
    # a no-op when the package isn't available.
    class FeedbackController:
        def start(self) -> None: pass
        def stop(self) -> None: pass
        def is_safe(self) -> bool: return True
        def get_fault(self) -> str: return ""
        def clear_fault(self) -> None: pass

BINARY = Path("/home/booster/tdkhanh/gesture_replay/build/gesture_replay")
LIB_PATH = ("/home/booster/booster_robotics_sdk/lib/aarch64:"
            "/home/booster/booster_robotics_sdk/third_party/lib/aarch64")
GESTURE_JOINT_SERVICE = "booster-gesture-joint.service"

def check_conflict() -> Optional[str]:
    """Return conflict description if another arm controller is active, else None."""
    try:
        result = subprocess.run(
            ["systemctl", "is-active", GESTURE_JOINT_SERVICE],
            capture_output=True, text=True, timeout=3,
        )
        if result.stdout.strip() == "active":
            return f"{GESTURE_JOINT_SERVICE} is running — stop it before replay"
    except FileNotFoundError:
        pass  # not a systemd system
    except Exception:
        pass
    return None

GESTURE_DIR = Path(os.environ.get("GESTURE_DIR", "/home/booster/tdkhanh/gesture_json"))
try:
    GESTURE_DIR.mkdir(parents=True, exist_ok=True)
except PermissionError:
    pass  # dev machine — /home/booster does not exist; directory created on robot at runtime


class GestureRunner:
    def __init__(self) -> None:
        self._proc: Optional[asyncio.subprocess.Process] = None
        self._status: str = "idle"   # idle | running | done | error
        self._active_file: Optional[str] = None
        self._on_message: Optional[Callable] = None  # async callback(dict)
        self._joint_task: Optional[asyncio.Task] = None
        self._last_error: Optional[str] = None
        self._feedback = FeedbackController()
        self._safety_task: Optional[asyncio.Task] = None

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

    async def run(self, filename: str) -> None:
        """Spawn gesture_replay for given JSON filename."""
        if self._status == "running":
            raise RuntimeError("Already running")

        path = GESTURE_DIR / filename
        if not path.exists():
            raise FileNotFoundError(f"{filename} not found")

        self._status = "running"   # set BEFORE await to prevent race
        self._active_file = filename
        self._last_error = None

        env = os.environ.copy()
        env["LD_LIBRARY_PATH"] = LIB_PATH

        try:
            self._proc = await asyncio.create_subprocess_exec(
                str(BINARY), "127.0.0.1", str(path),
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                env=env,
            )
        except Exception:
            self._status = "error"
            self._active_file = None
            raise

        self._joint_task = asyncio.create_task(self._start_joint_subscriber())

        # _feedback is a single long-lived instance reused across every run() —
        # clear_fault() before start() so a fault from a previous replay (which
        # stop() never clears) doesn't make _watch_safety() abort this new run
        # immediately even though the robot is fine now.
        self._feedback.clear_fault()
        self._feedback.start()
        self._safety_task = asyncio.create_task(self._watch_safety())

        # Auto-send Enter for "Press ENTER" prompts (after Phase 1 = 3s init)
        asyncio.create_task(self._auto_enter())
        # Stream stdout
        asyncio.create_task(self._stream_stdout())

    async def _auto_enter(self) -> None:
        """Send newline when gesture_replay waits for Enter."""
        if not self._proc:
            return
        await asyncio.sleep(4.0)   # Phase 1 takes 3s + margin
        try:
            if self._proc and self._proc.stdin:
                self._proc.stdin.write(b"\n")
                await self._proc.stdin.drain()
        except (BrokenPipeError, ProcessLookupError):
            pass  # process already exited

    async def _stream_stdout(self) -> None:
        if not self._proc or not self._proc.stdout:
            return
        try:
            async for line in self._proc.stdout:
                text = line.decode(errors="replace").rstrip()
                await self._emit({"type": "log", "text": text})
                # Capture [ERROR] lines as last_error for status API
                if "[ERROR]" in text:
                    self._last_error = text
            await self._proc.wait()
            code = self._proc.returncode
            if code == 0:
                self._status = "done"
                self._last_error = None
                await self._emit({"type": "log", "text": "[DONE] Gesture complete."})
                await self._emit({"type": "status", **self.status_dict()})
            else:
                self._status = "error"
                if not self._last_error:
                    self._last_error = f"Process exited with code {code}"
                await self._emit({"type": "error", "text": self._last_error})
                await self._emit({"type": "status", **self.status_dict()})
        except Exception as e:
            self._status = "error"
            self._last_error = str(e)
            await self._emit({"type": "error", "text": str(e)})
        finally:
            self._proc = None
            self._feedback.stop()
            if self._joint_task:
                self._joint_task.cancel()
                self._joint_task = None
            if self._safety_task:
                self._safety_task.cancel()
                self._safety_task = None

    async def _watch_safety(self) -> None:
        """Secondary safety monitor — polls FeedbackController.is_safe() while
        a replay is running. This is a backup to the C++ replay binary's own
        in-process fall/overheat check (which reacts within its 50Hz loop);
        this Python-side check goes through SIGTERM to the subprocess, so it
        is a full cycle slower and exists as a second independent guard plus
        the mechanism that surfaces a human-readable fault on the Web UI.
        """
        try:
            while self._status == "running":
                await asyncio.sleep(0.5)
                if not self._feedback.is_safe():
                    fault = self._feedback.get_fault()
                    await self._emit({"type": "error", "text": f"[SAFETY] {fault} — stopping."})
                    await self.stop()
                    break
        except asyncio.CancelledError:
            pass

    async def stop(self) -> None:
        if self._proc and self._status == "running":
            try:
                self._proc.send_signal(signal.SIGTERM)
                await asyncio.wait_for(self._proc.wait(), timeout=3.0)
            except (ProcessLookupError, asyncio.TimeoutError):
                if self._proc:
                    self._proc.kill()
            self._feedback.stop()
            if self._joint_task:
                self._joint_task.cancel()
                self._joint_task = None
            if self._safety_task:
                self._safety_task.cancel()
                self._safety_task = None
            self._status = "idle"
            self._active_file = None
            self._last_error = None
            self._proc = None
            await self._emit({"type": "log", "text": "[STOPPED] Gesture stopped."})
        elif self._status != "idle":
            # Process already exited on its own — just clean up
            self._feedback.stop()
            self._status = "idle"
            self._active_file = None
            self._last_error = None
            self._proc = None
            await self._emit({"type": "log", "text": "[STOPPED] Gesture already finished."})

    async def _start_joint_subscriber(self) -> None:
        """Read low_state ~10Hz and emit joint angles while running.

        Disabled by default because SDK pybind11 bindings crash the process
        (SIGABRT) when the subscriber is garbage-collected after replay ends.
        Set ENABLE_JOINT_SUBSCRIBER=1 to enable (may crash service on replay).
        """
        if os.environ.get("ENABLE_JOINT_SUBSCRIBER", "") != "1":
            return
        try:
            from booster_robotics_sdk_python import (
                ChannelFactory, B1LowStateSubscriber, B1JointIndex
            )
            ChannelFactory.Instance().Init(0, "127.0.0.1")
            latest: dict = {}

            def on_state(msg):
                q = msg.motor_state_parallel
                latest.update({
                    "L_ShP": round(q[B1JointIndex.kLeftShoulderPitch.value].q, 3),
                    "L_ShR": round(q[B1JointIndex.kLeftShoulderRoll.value].q, 3),
                    "L_ElP": round(q[B1JointIndex.kLeftElbowPitch.value].q, 3),
                    "L_ElY": round(q[B1JointIndex.kLeftElbowYaw.value].q, 3),
                    "R_ShP": round(q[B1JointIndex.kRightShoulderPitch.value].q, 3),
                    "R_ShR": round(q[B1JointIndex.kRightShoulderRoll.value].q, 3),
                    "R_ElP": round(q[B1JointIndex.kRightElbowPitch.value].q, 3),
                    "R_ElY": round(q[B1JointIndex.kRightElbowYaw.value].q, 3),
                })

            sub = B1LowStateSubscriber(on_state)
            sub.InitChannel()
            t = 0.0
            while self._status == "running":
                await asyncio.sleep(0.1)
                if latest:
                    await self._emit({"type": "joints", "t": round(t, 1), **latest})
                    t += 0.1
        except ImportError:
            pass  # SDK not available on dev machine
        except asyncio.CancelledError:
            pass
        except Exception as e:
            await self._emit({"type": "log", "text": f"[WARN] Joint subscriber: {e}"})

    def status_dict(self) -> dict:
        d: dict = {"status": self._status, "active_file": self._active_file}
        if self._last_error:
            d["last_error"] = self._last_error
        return d
