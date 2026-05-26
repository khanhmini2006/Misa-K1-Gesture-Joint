# tests/test_gesture_export.py
import sys, json, pytest
sys.path.insert(0, '..')
from gesture_joint.recording_export import frames_to_recording, angles_to_frame
from gesture_joint.joint_mapper import JointAngles

def _angles():
    return JointAngles(
        valid=True,
        l_shoulder_pitch=0.3, l_shoulder_roll=-0.1,
        l_elbow_pitch=0.5,    l_elbow_yaw=0.0,
        r_shoulder_pitch=0.3, r_shoulder_roll=0.1,
        r_elbow_pitch=0.5,    r_elbow_yaw=0.0,
    )

def test_angles_to_frame_fields():
    f = angles_to_frame(t=0.5, angles=_angles())
    assert f["t"] == pytest.approx(0.5)
    assert set(f["angles"].keys()) == {
        "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
        "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
    }

def test_frames_to_recording_metadata():
    frames = [angles_to_frame(i * 0.1, _angles()) for i in range(30)]
    rec = frames_to_recording(frames)
    assert rec["metadata"]["frame_count"] == 30
    assert rec["metadata"]["duration_s"] == pytest.approx(2.9, abs=0.01)
    assert "fps" in rec["metadata"]
    assert "created_at" in rec["metadata"]
    assert len(rec["frames"]) == 30

def test_frames_to_recording_empty():
    rec = frames_to_recording([])
    assert rec["metadata"]["frame_count"] == 0
    assert rec["metadata"]["duration_s"] == 0.0

def test_json_roundtrip():
    frames = [angles_to_frame(i * 0.1, _angles()) for i in range(5)]
    rec = frames_to_recording(frames)
    dumped = json.dumps(rec)
    loaded = json.loads(dumped)
    assert loaded["frames"][0]["angles"]["l_shoulder_pitch"] == pytest.approx(0.3)
