# gesture-playback/player.py
from __future__ import annotations
import threading
import time
from enum import Enum
from typing import Optional

from joint_angles import JointAngles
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
