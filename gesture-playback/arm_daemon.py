# gesture-playback/arm_daemon.py
"""Python client for C++ arm_ctrl_daemon (Unix socket)."""
from __future__ import annotations
import json
import socket
import threading
import time


class ArmDaemonError(RuntimeError):
    pass


class ArmDaemon:
    """Communicate with C++ arm_ctrl_daemon via Unix socket (/tmp/arm_ctrl.sock)."""

    def __init__(self, socket_path: str = "/tmp/arm_ctrl.sock", timeout: float = 30.0):
        self._path = socket_path
        self._timeout = timeout
        self._sock: socket.socket | None = None

    def _connect(self) -> socket.socket:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self._timeout)
        sock.connect(self._path)
        return sock

    def _send_cmd(self, cmd: dict) -> dict:
        sock = self._connect()
        try:
            sock.sendall((json.dumps(cmd) + "\n").encode())
            data = b""
            while True:
                chunk = sock.recv(4096)
                data += chunk
                if b"\n" in data:
                    break
            response = json.loads(data.decode().strip())
            if "error" in response:
                # Non-fatal errors returned as response, not exception
                pass
            return response
        finally:
            sock.close()

    def load(self, filepath: str) -> dict:
        return self._send_cmd({"cmd": "load", "path": filepath})

    def play(self):
        """Send play command, returns immediately. Daemon sends progress via socket."""
        self._send_cmd({"cmd": "play"})

    def stop(self):
        self._send_cmd({"cmd": "stop"})

    def status(self) -> dict:
        return self._send_cmd({"cmd": "status"})
