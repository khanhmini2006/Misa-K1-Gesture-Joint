# gesture-playback/server.py
from __future__ import annotations
import asyncio
import json
import os
import threading
from pathlib import Path

from fastapi import FastAPI, File, HTTPException, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from arm_daemon import ArmDaemon

# ---------------------------------------------------------------------------
# App & daemon client
# ---------------------------------------------------------------------------

app = FastAPI(title="Gesture Playback", version="2.0.0")

DAEMON_SOCK = os.environ.get("ARM_DAEMON_SOCK", "/tmp/arm_ctrl.sock")
daemon = ArmDaemon(socket_path=DAEMON_SOCK, timeout=30.0)

STATIC_DIR = Path(__file__).parent / "static"
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

# Track current state
_current_state = {"state": "idle", "frame": 0, "total": 0, "filename": ""}
_state_lock = threading.Lock()

# Will be set when playback is requested from daemon
_playback_fd: int | None = None

# ---------------------------------------------------------------------------
# Routes
# ---------------------------------------------------------------------------

@app.get("/")
async def index():
    return FileResponse(str(STATIC_DIR / "index.html"))


@app.post("/upload")
async def upload(file: UploadFile = File(...)):
    global _current_state
    with _state_lock:
        if _current_state["state"] == "playing":
            return JSONResponse(status_code=409,
                                content={"error": "Cannot upload while playing"})

    # Save uploaded file to a temp location the daemon can read
    tmp_path = f"/tmp/gesture_upload_{os.getpid()}.json"
    raw = await file.read()
    try:
        recording = json.loads(raw)
    except json.JSONDecodeError as e:
        return JSONResponse(status_code=400,
                            content={"error": f"Invalid JSON: {e}"})

    with open(tmp_path, "w") as f:
        json.dump(recording, f)

    # Tell daemon to load this file
    try:
        resp = daemon.load(tmp_path)
    except Exception as e:
        return JSONResponse(status_code=503,
                            content={"error": f"Daemon unavailable: {e}"})

    with _state_lock:
        _current_state = {
            "state": "loaded",
            "frame": 0,
            "total": resp.get("frame_count", 0),
            "filename": file.filename or "unknown.json",
        }
    return {
        "ok": True,
        "filename": file.filename,
        "frame_count": resp.get("frame_count", 0),
        "duration_s": recording["metadata"].get("duration_s", 0),
    }


@app.post("/play")
async def play():
    global _current_state
    with _state_lock:
        state = _current_state["state"]
    if state == "playing":
        return JSONResponse(status_code=409, content={"error": "Already playing"})
    if state == "idle":
        return JSONResponse(status_code=409, content={"error": "No file loaded"})

    # Play in background thread
    def _run():
        global _current_state
        sock = None
        try:
            import socket as _sock
            sock = _sock.socket(_sock.AF_UNIX, _sock.SOCK_STREAM)
            sock.settimeout(30.0)
            sock.connect(DAEMON_SOCK)
            sock.sendall(b'{"cmd":"play"}\n')

            buf = b""
            while True:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    msg = json.loads(line.decode())
                    with _state_lock:
                        _current_state = {
                            "state": msg.get("state", "playing"),
                            "frame": msg.get("frame", 0),
                            "total": msg.get("total", _current_state["total"]),
                            "filename": _current_state["filename"],
                        }
        except Exception:
            pass
        finally:
            if sock:
                sock.close()

    threading.Thread(target=_run, daemon=True).start()
    with _state_lock:
        _current_state["state"] = "playing"
        _current_state["frame"] = 0
    return {"ok": True}


@app.post("/stop")
async def stop():
    try:
        daemon.stop()
    except Exception:
        pass
    with _state_lock:
        _current_state["state"] = "idle"
    return {"ok": True}


@app.get("/status")
async def status():
    with _state_lock:
        return dict(_current_state)


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        prev_frame = -1
        while True:
            with _state_lock:
                s = dict(_current_state)
            if s["frame"] != prev_frame or s["state"] != "playing":
                await ws.send_json(s)
                prev_frame = s["frame"]
            if s["state"] == "idle":
                break
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        pass
