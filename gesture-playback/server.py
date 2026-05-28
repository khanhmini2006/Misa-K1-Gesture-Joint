# gesture-playback/server.py
from __future__ import annotations
import asyncio
import json
import os
from pathlib import Path

from fastapi import FastAPI, File, HTTPException, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from controller import JointController
from player import GesturePlayer

# ---------------------------------------------------------------------------
# App & player singleton
# ---------------------------------------------------------------------------

app = FastAPI(title="Gesture Playback", version="1.0.0")

_DRY_RUN = bool(os.environ.get("DRY_RUN", ""))

_ctrl = JointController(
    cfg_path=str(Path(__file__).parent / "configs" / "joint_limits.yaml"),
    ip="",
    dry_run=_DRY_RUN,
)
player = GesturePlayer(_ctrl)

STATIC_DIR = Path(__file__).parent / "static"
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

# ---------------------------------------------------------------------------
# Routes
# ---------------------------------------------------------------------------

@app.get("/robot-mode")
async def robot_mode():
    """Get current robot mode."""
    if _DRY_RUN:
        return {"mode": "dry-run", "safe_to_play": True}
    try:
        from booster_robotics_sdk_python import B1LocoClient, ChannelFactory, GetModeResponse
        resp = GetModeResponse()
        _ctrl._loco.GetMode(resp)
        mode_str = str(resp.mode)
        safe = "kWalking" in mode_str
        return {"mode": mode_str, "safe_to_play": safe}
    except Exception as e:
        return {"mode": f"error: {e}", "safe_to_play": False}


@app.get("/")
async def index():
    return FileResponse(str(STATIC_DIR / "index.html"))


@app.post("/upload")
async def upload(file: UploadFile = File(...)):
    if player.status()["state"] == "playing":
        return JSONResponse(status_code=409,
                            content={"error": "Cannot upload while playing"})
    raw = await file.read()
    try:
        recording = json.loads(raw)
    except json.JSONDecodeError as e:
        return JSONResponse(status_code=400,
                            content={"error": f"Invalid JSON: {e}"})
    frames   = recording["frames"]
    metadata = recording["metadata"]
    player.load(frames, metadata, filename=file.filename or "unknown.json")
    return {
        "ok":          True,
        "filename":    file.filename,
        "frame_count": metadata["frame_count"],
        "duration_s":  metadata["duration_s"],
    }


@app.post("/play")
async def play():
    try:
        player.play()
    except RuntimeError as e:
        return JSONResponse(status_code=409, content={"error": str(e)})
    return {"ok": True}


@app.post("/stop")
async def stop():
    player.stop()
    return {"ok": True}


@app.get("/status")
async def status():
    return player.status()


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            s = player.status()
            await ws.send_json(s)
            if s["state"] == "idle":
                break
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        pass
