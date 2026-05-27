# gesture-playback/tests/test_server.py
import json
import pytest
from fastapi.testclient import TestClient


@pytest.fixture
def client(monkeypatch):
    """TestClient with dry_run player."""
    import player as player_mod
    import server
    from joint_angles import JointAngles

    class _FakeCtrl:
        def send(self, a): return True
        def close(self): pass

    p = player_mod.GesturePlayer(_FakeCtrl())
    monkeypatch.setattr(server, "player", p)
    return TestClient(server.app)


_RECORDING = {
    "metadata": {"fps": 25.0, "frame_count": 2, "duration_s": 0.04,
                 "created_at": "2026-05-27T00:00:00"},
    "frames": [
        {"t": 0.0,  "angles": {"l_shoulder_pitch": 0.0, "l_shoulder_roll": -1.57,
                                "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
                                "r_shoulder_pitch": 0.0, "r_shoulder_roll": 1.57,
                                "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0}},
        {"t": 0.04, "angles": {"l_shoulder_pitch": 0.1, "l_shoulder_roll": -1.57,
                                "l_elbow_pitch": 0.0, "l_elbow_yaw": 0.0,
                                "r_shoulder_pitch": -0.1, "r_shoulder_roll": 1.57,
                                "r_elbow_pitch": 0.0, "r_elbow_yaw": 0.0}},
    ],
}


def test_status_initial_idle(client):
    r = client.get("/status")
    assert r.status_code == 200
    assert r.json()["state"] == "idle"


def test_upload_returns_ok(client):
    data = json.dumps(_RECORDING).encode()
    r = client.post("/upload",
                    files={"file": ("gesture_test.json", data, "application/json")})
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is True
    assert body["filename"] == "gesture_test.json"
    assert body["frame_count"] == 2
    assert body["duration_s"] == pytest.approx(0.04)


def test_status_loaded_after_upload(client):
    data = json.dumps(_RECORDING).encode()
    client.post("/upload", files={"file": ("g.json", data, "application/json")})
    r = client.get("/status")
    assert r.json()["state"] == "loaded"


def test_play_returns_ok(client):
    data = json.dumps(_RECORDING).encode()
    client.post("/upload", files={"file": ("g.json", data, "application/json")})
    r = client.post("/play")
    assert r.status_code == 200
    assert r.json()["ok"] is True


def test_play_without_upload_returns_409(client):
    r = client.post("/play")
    assert r.status_code == 409
    assert "error" in r.json()


def test_stop_returns_ok(client):
    r = client.post("/stop")
    assert r.status_code == 200
    assert r.json()["ok"] is True


def test_upload_while_playing_returns_409(client):
    import time
    data = json.dumps(_RECORDING).encode()
    client.post("/upload", files={"file": ("g.json", data, "application/json")})
    client.post("/play")
    r = client.post("/upload",
                    files={"file": ("g2.json", data, "application/json")})
    assert r.status_code == 409
    client.post("/stop")


def test_upload_invalid_json_returns_400(client):
    r = client.post("/upload",
                    files={"file": ("bad.json", b"not json", "application/json")})
    assert r.status_code == 400
