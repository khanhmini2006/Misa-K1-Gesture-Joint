import sys, json
sys.path.insert(0, '..')
import pytest
from csv_to_gesture import convert

_HEADER = ("t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,"
           "r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw")


def test_convert_writes_valid_gesture_json(tmp_path):
    csv_path = tmp_path / "in.csv"
    csv_path.write_text(
        _HEADER + "\n"
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8\n"
        "0.1,0.11,0.21,0.31,0.41,0.51,0.61,0.71,0.81\n"
    )
    out_path = tmp_path / "out.json"

    convert(str(csv_path), str(out_path))

    assert out_path.exists()
    data = json.loads(out_path.read_text())
    assert data["metadata"]["frame_count"] == 2
    assert data["metadata"]["duration_s"] == pytest.approx(0.1)
    assert len(data["frames"]) == 2
    assert data["frames"][0]["angles"]["l_shoulder_pitch"] == pytest.approx(0.1)
    assert data["frames"][1]["t"] == pytest.approx(0.1)


def test_convert_overwrites_existing_output(tmp_path):
    csv_path = tmp_path / "in.csv"
    csv_path.write_text(_HEADER + "\n0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8\n")
    out_path = tmp_path / "out.json"
    out_path.write_text('{"old": "data"}')

    convert(str(csv_path), str(out_path))

    data = json.loads(out_path.read_text())
    assert "old" not in data
    assert data["metadata"]["frame_count"] == 1


def test_convert_default_output_path_is_file_relative(tmp_path, monkeypatch):
    csv_path = tmp_path / "in.csv"
    csv_path.write_text(_HEADER + "\n0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8\n")
    monkeypatch.chdir(tmp_path)  # simulate running from a different CWD

    from csv_to_gesture import _default_output_path
    result = _default_output_path(str(csv_path))

    assert "recordings" in result
    # should NOT be relative to the (unrelated) tmp_path CWD
    assert not result.startswith(str(tmp_path))
