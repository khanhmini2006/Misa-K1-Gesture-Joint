# gesture-ui/server/gesture_runner.py
"""Manages one gesture_replay daemon subprocess — lifecycle: activate → play/home → deactivate."""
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
        pass
    except Exception:
        pass
    return None

GESTURE_DIR = Path(os.environ.get("GESTURE_DIR", "/home/booster/tdkhanh/gesture_json"))
try:
    GESTURE_DIR.mkdir(parents=True, exist_ok=True)
except PermissionError:
    pass


class GestureRunner:
    """Lifecycle state machine: not_activated → activating → idle → running/going_home → idle.

    The daemon binary (gesture_replay <iface>) runs in daemon mode by default —
    no --daemon flag needed. Commands are sent via stdin.
    """
    VALID_STATES = {"not_activated", "activating", "idle", "running", "going_home", "error"}

    def __init__(self) -> None:
        self._proc: Optional[asyncio.subprocess.Process] = None
        self._status: str = "not_activated"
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

    # ── Lifecycle ──────────────────────────────────────────────

    async def activate(self) -> None:
        """Spawn daemon, wait for [READY], transition to idle."""
        if self._status != "not_activated":
            raise RuntimeError(f"Cannot activate: status is {self._status}, expected not_activated")

        conflict = check_conflict()
        if conflict:
            raise RuntimeError(conflict)

        env = os.environ.copy()
        env["LD_LIBRARY_PATH"] = LIB_PATH

        try:
            self._proc = await asyncio.create_subprocess_exec(
                str(BINARY), "127.0.0.1",
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                env=env,
            )
        except Exception:
            self._status = "error"
            raise

        self._status = "activating"
        await self._emit({"type": "status", **self.status_dict()})
        self._stdout_task = asyncio.create_task(self._stream_activate())

        self._feedback.clear_fault()
        self._feedback.start()
        self._safety_task = asyncio.create_task(self._watch_safety())

    async def play(self, filename: str) -> None:
        """Send play command to daemon. Valid only when idle."""
        if self._status != "idle":
            raise RuntimeError(f"Cannot play: status is {self._status}, expected idle")
        path = GESTURE_DIR / filename
        if not path.exists():
            raise FileNotFoundError(f"{filename} not found")

        self._status = "running"
        self._active_file = filename
        self._last_error = None
        await self._emit({"type": "status", **self.status_dict()})

        cmd = f"play {path}\n"
        self._proc.stdin.write(cmd.encode())
        await self._proc.stdin.drain()

    async def go_home(self) -> None:
        """Send home command to daemon. Valid only when idle."""
        if self._status != "idle":
            raise RuntimeError(f"Cannot go home: status is {self._status}, expected idle")

        self._status = "going_home"
        await self._emit({"type": "status", **self.status_dict()})

        self._proc.stdin.write(b"home\n")
        await self._proc.stdin.drain()

    async def deactivate(self) -> None:
        """Stop daemon and release arm control."""
        if self._status == "not_activated":
            return

        if self._proc and self._proc.stdin and not self._proc.stdin.is_closing():
            try:
                self._proc.stdin.write(b"stop\n")
                await self._proc.stdin.drain()
                await asyncio.wait_for(self._proc.wait(), timeout=3.0)
            except (BrokenPipeError, ProcessLookupError, asyncio.TimeoutError):
                if self._proc:
                    try:
                        self._proc.kill()
                    except ProcessLookupError:
                        pass
        self._cleanup()
        self._status = "not_activated"
        self._active_file = None
        await self._emit({"type": "status", **self.status_dict()})

    # ── Daemon stdout handlers ─────────────────────────────────

    async def _stream_activate(self) -> None:
        """Read stdout until [READY], then transition to idle and switch handler."""
        if not self._proc or not self._proc.stdout:
            return
        try:
            async for line in self._proc.stdout:
                text = line.decode(errors="replace").rstrip()
                await self._emit({"type": "log", "text": text})
                if "[READY]" in text:
                    self._status = "idle"
                    await self._emit({"type": "status", **self.status_dict()})
                    self._stdout_task = asyncio.create_task(self._stream_daemon())
                    return
                if "[ERROR]" in text:
                    self._last_error = text
        except asyncio.CancelledError:
            pass
        except Exception as e:
            self._status = "error"
            self._last_error = str(e)
            await self._emit({"type": "error", "text": str(e)})

    async def _stream_daemon(self) -> None:
        """Read stdout during daemon operation. Handles [DONE]/[HOME]/[ERROR]/[SAFETY]."""
        if not self._proc or not self._proc.stdout:
            return
        try:
            async for line in self._proc.stdout:
                text = line.decode(errors="replace").rstrip()
                await self._emit({"type": "log", "text": text})
                if "[DONE]" in text:
                    self._status = "idle"
                    self._active_file = None
                    self._last_error = None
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
        except asyncio.CancelledError:
            pass
        except Exception as e:
            self._status = "error"
            self._last_error = str(e)
            await self._emit({"type": "error", "text": str(e)})
        finally:
            self._feedback.stop()
            self._cleanup_task_refs()

    # ── Safety ─────────────────────────────────────────────────

    async def _watch_safety(self) -> None:
        """Secondary safety monitor — polls FeedbackController every 0.5s."""
        try:
            while self._status in ("activating", "idle", "running", "going_home"):
                await asyncio.sleep(0.5)
                if not self._feedback.is_safe():
                    fault = self._feedback.get_fault()
                    await self._emit({"type": "error", "text": f"[SAFETY] {fault} — stopping."})
                    await self.stop()
                    break
        except asyncio.CancelledError:
            pass

    async def stop(self) -> None:
        """Stop current operation (playback or home). Sends SIGTERM to daemon.

        The daemon handles SIGTERM with its own safety ramp-out from current position,
        then ScopeGuard restores UpperBodyCustomControl(false). This is different
        from deactivate() which sends 'stop\n' for a clean exit.
        """
        if self._proc and self._status in ("running", "going_home"):
            try:
                self._proc.send_signal(signal.SIGTERM)
                await asyncio.wait_for(self._proc.wait(), timeout=3.0)
            except (ProcessLookupError, asyncio.TimeoutError):
                if self._proc:
                    self._proc.kill()
            self._feedback.stop()
            self._status = "not_activated"
            self._active_file = None
            self._last_error = None
            self._proc = None
            await self._emit({"type": "log", "text": "[STOPPED] Daemon stopped."})
            await self._emit({"type": "status", **self.status_dict()})
        elif self._status != "idle":
            self._feedback.stop()
            self._status = "not_activated"
            self._active_file = None
            self._last_error = None
            self._proc = None
            await self._emit({"type": "log", "text": "[STOPPED] Already finished."})

    # ── Joint subscriber (disabled by default) ─────────────────

    async def _start_joint_subscriber(self) -> None:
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
            while self._status in ("running", "going_home"):
                await asyncio.sleep(0.1)
                if latest:
                    await self._emit({"type": "joints", "t": round(t, 1), **latest})
                    t += 0.1
        except ImportError:
            pass
        except asyncio.CancelledError:
            pass
        except Exception as e:
            await self._emit({"type": "log", "text": f"[WARN] Joint subscriber: {e}"})

    # ── Helpers ────────────────────────────────────────────────

    def _cleanup(self) -> None:
        self._feedback.stop()
        self._cleanup_task_refs()
        self._proc = None

    def _cleanup_task_refs(self) -> None:
        if self._joint_task:
            self._joint_task.cancel()
            self._joint_task = None
        if self._safety_task:
            self._safety_task.cancel()
            self._safety_task = None
        if self._stdout_task:
            self._stdout_task.cancel()
            self._stdout_task = None

    def status_dict(self) -> dict:
        d: dict = {"status": self._status, "active_file": self._active_file}
        if self._last_error:
            d["last_error"] = self._last_error
        return d
