# gesture-playback/tests/test_player.py
import time
import pytest
from joint_angles import JointAngles
from player import GesturePlayer


class _FakeController:
    """Captures sent angles without SDK."""
    def __init__(self):
        self.sent: list[JointAngles] = []
    def send(self, angles: JointAngles) -> bool:
        self.sent.append(angles)
        return True
    def close(self): pass


FRAMES_2 = [
    {"t": 0.0,  "angles": {"l_shoulder_pitch": 0.1, "l_shoulder_roll": -1.0,
                             "l_elbow_pitch": 0.2, "l_elbow_yaw": 0.0,
                             "r_shoulder_pitch": -0.1, "r_shoulder_roll": 1.0,
                             "r_elbow_pitch": 0.3, "r_elbow_yaw": 0.0}},
    {"t": 0.04, "angles": {"l_shoulder_pitch": 0.2, "l_shoulder_roll": -0.9,
                             "l_elbow_pitch": 0.3, "l_elbow_yaw": 0.0,
                             "r_shoulder_pitch": -0.2, "r_shoulder_roll": 0.9,
                             "r_elbow_pitch": 0.4, "r_elbow_yaw": 0.0}},
]
METADATA = {"fps": 25.0, "frame_count": 2, "duration_s": 0.04}


def test_initial_state_is_idle():
    p = GesturePlayer(_FakeController())
    s = p.status()
    assert s["state"] == "idle"
    assert s["frame"] == 0
    assert s["total"] == 0
    assert s["filename"] == ""


def test_load_transitions_to_loaded():
    p = GesturePlayer(_FakeController())
    p.load(FRAMES_2, METADATA, "test.json")
    s = p.status()
    assert s["state"] == "loaded"
    assert s["total"] == 2
    assert s["filename"] == "test.json"


def test_play_transitions_to_playing_then_idle():
    ctrl = _FakeController()
    p = GesturePlayer(ctrl)
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    assert p.status()["state"] == "playing"
    time.sleep(0.3)  # wait for 2-frame playback + HOME
    assert p.status()["state"] == "idle"


def test_play_sends_frames_then_home():
    ctrl = _FakeController()
    p = GesturePlayer(ctrl)
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    time.sleep(0.3)
    # 2 frames + 1 HOME
    assert len(ctrl.sent) == 3
    # Last sent is HOME
    home = JointAngles.home()
    last = ctrl.sent[-1]
    assert last.l_shoulder_roll == home.l_shoulder_roll
    assert last.r_shoulder_roll == home.r_shoulder_roll


def test_play_raises_when_already_playing():
    p = GesturePlayer(_FakeController())
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    with pytest.raises(RuntimeError, match="Already playing"):
        p.play()
    p.stop()


def test_play_raises_when_no_file_loaded():
    p = GesturePlayer(_FakeController())
    with pytest.raises(RuntimeError, match="No file loaded"):
        p.play()


def test_load_raises_when_playing():
    p = GesturePlayer(_FakeController())
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    with pytest.raises(RuntimeError, match="Cannot load while playing"):
        p.load(FRAMES_2, METADATA, "test2.json")
    p.stop()


def test_stop_sends_home_and_returns_idle():
    ctrl = _FakeController()
    p = GesturePlayer(ctrl)
    p.load(FRAMES_2, METADATA, "test.json")
    p.play()
    time.sleep(0.01)
    p.stop()
    assert p.status()["state"] == "idle"
    # HOME was sent
    assert any(a.l_shoulder_roll == JointAngles.home().l_shoulder_roll for a in ctrl.sent)
