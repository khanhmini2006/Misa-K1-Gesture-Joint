import sys, pytest, math
import numpy as np
sys.path.insert(0, '..')
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM

def _pose(overrides: dict = {}) -> PoseResult:
    """Pose mặc định: người đứng thẳng tay xuống (Y DOWN, verified raw data).

    Upper arm: shoulder→elbow points DOWN (+Y direction in MP)
    At rest: upper_arm vector = (0, +0.24, 0) — Y positive = down
    """
    defaults = {
        int(LM.NOSE):           np.array([-0.056, -0.501, -0.513]),
        int(LM.LEFT_EAR):       np.array([ 0.050, -0.490, -0.480]),
        int(LM.RIGHT_EAR):      np.array([-0.120, -0.485, -0.490]),
        int(LM.LEFT_SHOULDER):  np.array([ 0.170, -0.390,  0.000]),
        int(LM.RIGHT_SHOULDER): np.array([-0.170, -0.390,  0.000]),
        int(LM.LEFT_ELBOW):     np.array([ 0.170, -0.150,  0.000]),
        int(LM.RIGHT_ELBOW):    np.array([-0.170, -0.150,  0.000]),
        int(LM.LEFT_WRIST):     np.array([ 0.170,  0.080,  0.000]),
        int(LM.RIGHT_WRIST):    np.array([-0.170,  0.080,  0.000]),
    }
    defaults.update(overrides)
    return PoseResult(valid=True, landmarks=defaults)

def _mapper() -> JointMapper:
    return JointMapper.from_config(
        'gesture_joint/configs/joint_limits.yaml',
        'gesture_joint/configs/mapper_params.yaml')

def test_arms_down_gives_home_roll():
    """Tay thả xuống → shoulder_roll gần HOME (-1.57 left, +1.57 right)."""
    angles = _mapper().compute(_pose())
    assert angles.valid
    assert abs(angles.l_shoulder_roll - (-1.570)) < 0.4, \
        f"l_roll expected ~-1.57, got {angles.l_shoulder_roll:.3f}"
    assert abs(angles.r_shoulder_roll - (+1.570)) < 0.4, \
        f"r_roll expected ~+1.57, got {angles.r_shoulder_roll:.3f}"

def test_arm_raised_sideways_gives_small_roll():
    """Tay dang ngang (same Y as shoulder) → shoulder_roll gần 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW): np.array([0.400, -0.390, 0.0]),
        int(LM.LEFT_WRIST): np.array([0.600, -0.390, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert abs(angles.l_shoulder_roll) < 0.5, \
        f"Horizontal arm should have small roll, got {angles.l_shoulder_roll:.3f}"

def test_elbow_bent_gives_positive_elbow_pitch():
    """Khuỷu gập → elbow_pitch > 0."""
    pose = _pose({
        int(LM.LEFT_WRIST): np.array([0.050, -0.150, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.l_elbow_pitch > 0.3, \
        f"Bent elbow should give elbow_pitch > 0.3, got {angles.l_elbow_pitch:.3f}"

def test_elbow_pitch_within_safe_limits():
    """Elbow pitch luôn trong safe limits [0, 2.0]."""
    angles = _mapper().compute(_pose())
    assert 0.0 <= angles.l_elbow_pitch <= 2.0
    assert 0.0 <= angles.r_elbow_pitch <= 2.0

def test_shoulder_pitch_arm_forward():
    """Tay đưa về phía camera (Z-) → shoulder_pitch > 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW): np.array([0.170, -0.390, -0.250]),
        int(LM.LEFT_WRIST): np.array([0.170, -0.390, -0.450]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.l_shoulder_pitch > 0.2, \
        f"Arm forward should give pitch > 0.2, got {angles.l_shoulder_pitch:.3f}"

def test_invalid_pose_returns_invalid():
    angles = _mapper().compute(PoseResult(valid=False, landmarks={}))
    assert not angles.valid

def test_head_yaw_right_is_negative():
    """Quay đầu phải → head_yaw âm (SDK: yaw-=right)."""
    pose = _pose({
        int(LM.LEFT_EAR):  np.array([ 0.050, -0.490, -0.560]),
        int(LM.RIGHT_EAR): np.array([-0.100, -0.485, -0.420]),
    })
    angles = _mapper().compute(pose)
    assert angles.head_yaw < 0.0
