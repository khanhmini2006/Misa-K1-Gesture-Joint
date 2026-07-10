import sys
sys.path.insert(0, '..')
import pytest
from gesture_joint.csv_loader import load_csv
from gesture_joint.joint_mapper import JointAngles

_HEADER = ("t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,"
           "r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch,r_elbow_yaw")


def _write_csv(tmp_path, lines: list[str]) -> str:
    p = tmp_path / "test.csv"
    p.write_text("\n".join([_HEADER] + lines) + "\n")
    return str(p)


def test_load_valid_csv_returns_frames(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
        "0.1,0.11,0.21,0.31,0.41,0.51,0.61,0.71,0.81",
    ])

    frames = load_csv(path)

    assert len(frames) == 2
    t0, angles0 = frames[0]
    assert t0 == pytest.approx(0.0)
    assert isinstance(angles0, JointAngles)
    assert angles0.valid is True
    assert angles0.l_shoulder_pitch == pytest.approx(0.1)
    assert angles0.r_elbow_yaw == pytest.approx(0.8)
    t1, angles1 = frames[1]
    assert t1 == pytest.approx(0.1)
    assert angles1.l_shoulder_pitch == pytest.approx(0.11)


@pytest.mark.parametrize("bad_value", ["nan", "inf", "-inf"])
def test_non_finite_joint_value_raises(tmp_path, bad_value):
    path = _write_csv(tmp_path, [
        f"0.0,{bad_value},0.2,0.3,0.4,0.5,0.6,0.7,0.8",
    ])

    with pytest.raises(ValueError, match="non-finite"):
        load_csv(path)


@pytest.mark.parametrize("bad_value", ["nan", "inf", "-inf"])
def test_non_finite_timestamp_raises(tmp_path, bad_value):
    path = _write_csv(tmp_path, [
        f"{bad_value},0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
    ])

    with pytest.raises(ValueError, match="non-finite"):
        load_csv(path)


def test_missing_column_raises_value_error(tmp_path):
    p = tmp_path / "bad.csv"
    p.write_text(
        "t,l_shoulder_pitch,l_shoulder_roll,l_elbow_pitch,l_elbow_yaw,"
        "r_shoulder_pitch,r_shoulder_roll,r_elbow_pitch\n"  # missing r_elbow_yaw
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7\n"
    )

    with pytest.raises(ValueError, match="r_elbow_yaw"):
        load_csv(str(p))


def test_empty_file_raises_value_error(tmp_path):
    path = _write_csv(tmp_path, [])

    with pytest.raises(ValueError, match="no data rows"):
        load_csv(path)


def test_non_increasing_t_raises_value_error(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
        "0.0,0.11,0.21,0.31,0.41,0.51,0.61,0.71,0.81",  # same t as row 1
    ])

    with pytest.raises(ValueError, match="not strictly increasing"):
        load_csv(path)


def test_non_numeric_value_raises_value_error(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,not_a_number,0.2,0.3,0.4,0.5,0.6,0.7,0.8",
    ])

    with pytest.raises(ValueError, match="could not parse"):
        load_csv(path)


def test_extra_column_is_ignored(tmp_path):
    p = tmp_path / "extra.csv"
    p.write_text(
        _HEADER + ",head_yaw\n"
        "0.0,0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.05\n"
    )

    frames = load_csv(str(p))

    assert len(frames) == 1
    assert frames[0][1].l_shoulder_pitch == pytest.approx(0.1)


def test_values_beyond_urdf_limits_are_clipped(tmp_path):
    # l_elbow_yaw urdf range is [-2.44, 0.0] — feed values far outside both ends
    path = _write_csv(tmp_path, [
        "0.0,0.0,0.0,0.0,-99.0,0.0,0.0,0.0,99.0",
    ])

    frames = load_csv(path)

    _, angles = frames[0]
    assert angles.l_elbow_yaw == pytest.approx(-2.44 + 0.05)
    assert angles.r_elbow_yaw == pytest.approx(2.44 - 0.05)


def test_values_within_urdf_limits_pass_through_unchanged(tmp_path):
    path = _write_csv(tmp_path, [
        "0.0,-3.316,-1.74,-2.27,-2.44,1.22,1.74,2.27,2.44",
    ])

    frames = load_csv(path)

    _, angles = frames[0]
    assert angles.l_shoulder_pitch == pytest.approx(-3.316 + 0.05)
    assert angles.l_shoulder_roll == pytest.approx(-1.74 + 0.05)
    assert angles.l_elbow_pitch == pytest.approx(-2.27 + 0.05)
    assert angles.l_elbow_yaw == pytest.approx(-2.44 + 0.05)
    assert angles.r_shoulder_pitch == pytest.approx(1.22 - 0.05)
    assert angles.r_shoulder_roll == pytest.approx(1.74 - 0.05)
    assert angles.r_elbow_pitch == pytest.approx(2.27 - 0.05)
    assert angles.r_elbow_yaw == pytest.approx(2.44 - 0.05)
