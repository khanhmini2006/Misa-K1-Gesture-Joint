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
    """Tay đưa về phía camera (Z+ trong MP frame) → shoulder_pitch > 0."""
    pose = _pose({
        int(LM.LEFT_ELBOW): np.array([0.170, -0.390, +0.250]),
        int(LM.LEFT_WRIST): np.array([0.170, -0.390, +0.450]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.l_shoulder_pitch > 0.2, \
        f"Arm forward (Z+) should give pitch > 0.2, got {angles.l_shoulder_pitch:.3f}"

def test_invalid_pose_returns_invalid():
    angles = _mapper().compute(PoseResult(valid=False, landmarks={}))
    assert not angles.valid

def test_pose_result_has_visibility():
    """PoseResult phải có visibility dict khi valid."""
    pr = PoseResult(valid=True, landmarks={}, visibility={0: 0.9, 1: 0.7})
    assert pr.visibility[0] == 0.9
    assert pr.visibility[1] == 0.7

def test_pose_result_visibility_defaults_empty():
    """PoseResult invalid → visibility rỗng."""
    pr = PoseResult(valid=False, landmarks={})
    assert pr.visibility == {}


def test_elbow_yaw_gain_scales_with_visibility():
    """Visibility cao → gain lớn → elbow_yaw lớn hơn."""
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    shoulder = np.array([0.0, 0.0, 0.0])
    elbow    = np.array([0.2, 0.0, 0.0])
    wrist    = np.array([0.2, 0.2, 0.0])

    lm = {
        int(LM.LEFT_SHOULDER): shoulder,
        int(LM.LEFT_ELBOW):    elbow,
        int(LM.LEFT_WRIST):    wrist,
        int(LM.RIGHT_SHOULDER):shoulder,
        int(LM.RIGHT_ELBOW):   elbow,
        int(LM.RIGHT_WRIST):   wrist,
    }

    pose_high = PoseResult(valid=True, landmarks=lm,
                           visibility={i: 1.0 for i in lm})
    pose_low  = PoseResult(valid=True, landmarks=lm,
                           visibility={i: 0.4 for i in lm})

    mapper = _mapper()
    a_high = mapper.compute(pose_high)
    a_low  = mapper.compute(pose_low)

    assert abs(a_high.l_elbow_yaw) > abs(a_low.l_elbow_yaw), \
        f"High vis {a_high.l_elbow_yaw:.3f} should > low vis {a_low.l_elbow_yaw:.3f}"


def test_elbow_yaw_gain_has_floor():
    """Gain không về 0 hoàn toàn dù visibility = 0."""
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    shoulder = np.array([0.0, 0.0, 0.0])
    elbow    = np.array([0.2, 0.0, 0.0])
    wrist    = np.array([0.2, 0.3, 0.0])

    lm = {
        int(LM.LEFT_SHOULDER): shoulder,
        int(LM.LEFT_ELBOW):    elbow,
        int(LM.LEFT_WRIST):    wrist,
        int(LM.RIGHT_SHOULDER):shoulder,
        int(LM.RIGHT_ELBOW):   elbow,
        int(LM.RIGHT_WRIST):   wrist,
    }
    pose = PoseResult(valid=True, landmarks=lm,
                      visibility={i: 0.0 for i in lm})
    a = _mapper().compute(pose)
    assert a.valid
    # min_gain=0.05 floor ensures elbow_yaw is not zero even at visibility=0
    assert abs(a.l_elbow_yaw) > 0, \
        f"Floor gain should produce non-zero elbow_yaw, got {a.l_elbow_yaw:.4f}"


def test_mapper_works_without_visibility():
    """JointMapper hoạt động khi PoseResult.visibility rỗng (backward compat).

    visibility={} → vis.get(idx, 1.0) returns 1.0 for all joints
    → adaptive_gain = base_gain (full gain, no reduction)
    """
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    lm = {
        int(LM.LEFT_SHOULDER):  np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):     np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):     np.array([0.4, 0.0, 0.0]),
        int(LM.RIGHT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):    np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):    np.array([-0.4, 0.0, 0.0]),
    }
    # No visibility kwarg → defaults to {}
    pose = PoseResult(valid=True, landmarks=lm)
    a = _mapper().compute(pose)
    assert a.valid

    # Same result as explicit visibility=1.0 for all
    pose_full_vis = PoseResult(valid=True, landmarks=lm,
                               visibility={i: 1.0 for i in lm})
    a_full = _mapper().compute(pose_full_vis)
    assert abs(a.l_elbow_yaw - a_full.l_elbow_yaw) < 1e-9
    assert abs(a.l_shoulder_roll - a_full.l_shoulder_roll) < 1e-9
