import sys, numpy as np, pytest
sys.path.insert(0, '..')
from pathlib import Path
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM


def _pose(lm_dict):
    return PoseResult(valid=True, landmarks=lm_dict,
                      visibility={k: 0.9 for k in lm_dict})

def _invalid():
    return PoseResult(valid=False, landmarks={}, visibility={})

L_SH = int(LM.LEFT_SHOULDER)
L_EL = int(LM.LEFT_ELBOW)
L_WR = int(LM.LEFT_WRIST)
R_SH = int(LM.RIGHT_SHOULDER)
R_EL = int(LM.RIGHT_ELBOW)
R_WR = int(LM.RIGHT_WRIST)
REQUIRED = [L_SH, L_EL, L_WR, R_SH, R_EL, R_WR]

def _flat_pose(z_val=0.0):
    lm = {i: np.array([0.1*i, 0.0, z_val], dtype=np.float32) for i in REQUIRED}
    return _pose(lm)


def test_z_smoothed_more_than_xy():
    """Z spike is smoothed more than XY spike."""
    from gesture_joint.temporal_smoother import TemporalLandmarkSmoother
    ts = TemporalLandmarkSmoother(alpha_xy=0.8, alpha_z=0.3, warm_frames=1)
    ts.update(_flat_pose(z_val=0.0), timestamp=0.0)
    lm_spike = {i: np.array([0.1*i, 0.0, 1.0], dtype=np.float32) for i in REQUIRED}
    result = ts.update(_pose(lm_spike), timestamp=0.1)
    z_out = result.landmarks[L_SH][2]
    assert abs(z_out - 0.3) < 0.05, f"Z should be ~0.3 (alpha_z=0.3), got {z_out:.3f}"
    assert z_out < 0.8, "Z should be smoothed more than XY would be"


def test_warm_frames_returns_raw():
    """First warm_frames frames: output = raw input."""
    from gesture_joint.temporal_smoother import TemporalLandmarkSmoother
    ts = TemporalLandmarkSmoother(alpha_xy=0.8, alpha_z=0.3, warm_frames=3)
    lm = {i: np.array([1.0, 2.0, 3.0], dtype=np.float32) for i in REQUIRED}
    p = _pose(lm)
    for frame in range(3):
        result = ts.update(p, timestamp=float(frame) * 0.1)
        z_out = result.landmarks[L_SH][2]
        assert abs(z_out - 3.0) < 1e-5, f"Frame {frame}: warm raw expected, got {z_out}"


def test_invalid_pose_returns_last_valid_state():
    """Pose invalid: return last smooth state with valid=True."""
    from gesture_joint.temporal_smoother import TemporalLandmarkSmoother
    ts = TemporalLandmarkSmoother(alpha_xy=0.8, alpha_z=0.3, warm_frames=1)
    lm = {i: np.array([1.0, 2.0, 3.0], dtype=np.float32) for i in REQUIRED}
    ts.update(_pose(lm), timestamp=0.0)
    result = ts.update(_invalid(), timestamp=0.1)
    assert result.valid, "Should return valid=True with last state"
    assert abs(result.landmarks[L_SH][2] - 3.0) < 0.1


def test_never_valid_returns_invalid():
    """No valid pose ever → return invalid."""
    from gesture_joint.temporal_smoother import TemporalLandmarkSmoother
    ts = TemporalLandmarkSmoother()
    result = ts.update(_invalid(), timestamp=0.0)
    assert not result.valid


def test_from_config():
    """from_config loads params from YAML."""
    from gesture_joint.temporal_smoother import TemporalLandmarkSmoother
    params_path = str(Path(__file__).parents[1] / 'gesture_joint' / 'configs' / 'mapper_params.yaml')
    ts = TemporalLandmarkSmoother.from_config(params_path)
    assert ts._alpha_xy == 0.8
    assert ts._alpha_z  == 0.3
    assert ts._warm_frames == 3
