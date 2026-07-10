from __future__ import annotations
import json
from pathlib import Path

from fastapi import FastAPI, HTTPException, UploadFile, File, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from gesture_runner import GestureRunner, GESTURE_DIR, check_conflict

app = FastAPI(title="Gesture Replay UI")
runner = GestureRunner()
_ws_clients: list[WebSocket] = []


async def _broadcast(msg: dict) -> None:
    text = json.dumps(msg)
    dead = []
    for ws in _ws_clients:
        try:
            await ws.send_text(text)
        except Exception:
            dead.append(ws)
    for ws in dead:
        _ws_clients.remove(ws)

runner.set_message_callback(_broadcast)


@app.post("/api/upload")
async def upload_json(file: UploadFile = File(...)):
    if not file.filename.endswith(".json"):
        raise HTTPException(400, "Only .json files accepted")
    content = await file.read()
    try:
        json.loads(content)
    except json.JSONDecodeError:
        raise HTTPException(400, "Invalid JSON content")
    dest = GESTURE_DIR / file.filename
    dest.write_bytes(content)
    return {"filename": file.filename, "size": len(content)}


@app.get("/api/files")
async def list_files():
    files = []
    for p in sorted(GESTURE_DIR.glob("*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
        try:
            data = json.loads(p.read_bytes())
            duration = data.get("metadata", {}).get("duration_s", 0)
        except Exception:
            duration = 0
        files.append({"name": p.name, "size": p.stat().st_size, "duration": duration})
    return {"files": files}


@app.delete("/api/files/{name}")
async def delete_file(name: str):
    path = GESTURE_DIR / name
    if not path.exists():
        raise HTTPException(404, "File not found")
    path.unlink()
    return {"deleted": name}


@app.post("/api/activate")
async def activate_gesture():
    try:
        await runner.activate()
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    return {"status": runner.status}


@app.post("/api/run/{name}")
async def run_gesture(name: str):
    try:
        await runner.play(name)
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    except FileNotFoundError:
        raise HTTPException(404, f"{name} not found")
    except Exception as e:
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


@app.post("/api/stop")
async def stop_gesture():
    if runner.status not in ("running", "going_home"):
        raise HTTPException(400, "No active operation to stop")
    await runner.stop()
    return {"status": "stopped"}


@app.get("/api/status")
async def get_status():
    return {**runner.status_dict(), "conflict": check_conflict()}


@app.websocket("/ws")
async def ws_endpoint(websocket: WebSocket):
    await websocket.accept()
    _ws_clients.append(websocket)
    await websocket.send_text(json.dumps({"type": "status", **runner.status_dict(), "conflict": check_conflict()}))
    try:
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        if websocket in _ws_clients:
            _ws_clients.remove(websocket)


static_dir = Path(__file__).parent / "static"
static_dir.mkdir(exist_ok=True)
app.mount("/", StaticFiles(directory=str(static_dir), html=True), name="static")


if __name__ == "__main__":
    import uvicorn
    uvicorn.run("main:app", host="0.0.0.0", port=8081, reload=False)
