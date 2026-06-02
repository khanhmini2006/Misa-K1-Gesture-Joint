import sys, pytest, math, os
import numpy as np
sys.path.insert(0, '..')
from gesture_joint.joint_mapper import JointMapper, JointAngles
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def _pose(overrides: dict = {}) -> PoseResult:
    """Pose mặc định: người đứng thẳng tay xuống (Y DOWN, verified raw data).

    Upper arm: shoulder→elbow points DOWN (+Y direction in MP)
    At rest: upper_arm vector = (0, +0.24, 0) — Y positive = down
    """
    defaults = {
        int(LM.NOSE):           np.array([-0.056, -0.501, -0.513]),
        int(LM.LEFT_EAR):       np.array([ 0.050, -0.490, -0.480]),
        int(LM.RIGHT_EAR):      np.array([-0.120, -0.485, -0.490]),
        int(LM.LEFT_HIP):       np.array([ 0.100, -0.050,  0.000]),
        int(LM.RIGHT_HIP):      np.array([-0.100, -0.050,  0.000]),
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
        os.path.join(_PROJECT_ROOT, 'gesture_joint/configs/joint_limits.yaml'),
        os.path.join(_PROJECT_ROOT, 'gesture_joint/configs/mapper_params.yaml'))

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

def test_elbow_bent_gives_left_negative_right_positive_yaw():
    """Khuỷu gập → LEFT elbow_yaw âm, RIGHT elbow_yaw dương (URDF mirror)."""
    pose = _pose({
        int(LM.LEFT_WRIST): np.array([0.050, -0.150, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.l_elbow_yaw < -0.3, \
        f"Bent left elbow should give negative yaw, got {angles.l_elbow_yaw:.3f}"
    assert abs(angles.r_elbow_yaw) < 0.1, \
        f"Straight right elbow should give ~0 yaw, got {angles.r_elbow_yaw:.3f}"


def test_elbow_yaw_within_safe_limits():
    """Elbow yaw (HINGE) trong safe limits — mirrored LEFT vs RIGHT."""
    angles = _mapper().compute(_pose())
    # LEFT:  [-1.5, 0]
    assert -1.5 <= angles.l_elbow_yaw <= 0.0, \
        f"Left elbow_yaw {angles.l_elbow_yaw:.3f} out of [-1.5, 0]"
    # RIGHT: [0, +1.5]
    assert 0.0 <= angles.r_elbow_yaw <= 1.5, \
        f"Right elbow_yaw {angles.r_elbow_yaw:.3f} out of [0, +1.5]"


def test_bent_right_elbow_positive_yaw():
    """Gập khuỷu phải → elbow_yaw dương (inward bend)."""
    pose = _pose({
        int(LM.RIGHT_WRIST): np.array([-0.050, -0.150, 0.0]),
    })
    angles = _mapper().compute(pose)
    assert angles.valid
    assert angles.r_elbow_yaw > 0.3, \
        f"Bent right elbow should give positive elbow_yaw, got {angles.r_elbow_yaw:.3f}"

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


def test_elbow_pitch_gain_scales_with_visibility():
    """Visibility cao → gain lớn → |elbow_pitch| (TWIST/swivel) lớn hơn.

    elbow_pitch = swivel × adaptive_gain.
    Higher visibility → higher gain → more swivel response.
    """
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    shoulder = np.array([0.0, 0.0, 0.0])
    elbow    = np.array([0.2, 0.0, 0.0])
    wrist    = np.array([0.2, 0.2, 0.0])

    lm = {
        int(LM.LEFT_SHOULDER): shoulder,
        int(LM.LEFT_ELBOW):    elbow,
        int(LM.LEFT_WRIST):    wrist,
        int(LM.RIGHT_SHOULDER): shoulder,
        int(LM.RIGHT_ELBOW):    elbow,
        int(LM.RIGHT_WRIST):    wrist,
        int(LM.LEFT_HIP):       np.array([0.1, -0.05, 0.0]),
        int(LM.RIGHT_HIP):      np.array([-0.1, -0.05, 0.0]),
    }

    pose_high = PoseResult(valid=True, landmarks=lm,
                           visibility={i: 1.0 for i in lm})
    pose_low  = PoseResult(valid=True, landmarks=lm,
                           visibility={i: 0.4 for i in lm})

    mapper = _mapper()
    a_high = mapper.compute(pose_high)
    a_low  = mapper.compute(pose_low)

    assert abs(a_high.l_elbow_pitch) >= abs(a_low.l_elbow_pitch), \
        f"High vis |ep|={abs(a_high.l_elbow_pitch):.3f} should >= low vis |ep|={abs(a_low.l_elbow_pitch):.3f}"


def test_elbow_pitch_gain_has_floor():
    """Gain không về 0 hoàn toàn dù visibility = 0 (min_gain=0.05 floor)."""
    from gesture_joint.pose_estimator import PoseResult
    from mediapipe.tasks.python.vision import PoseLandmark as LM

    shoulder = np.array([0.0, 0.0, 0.0])
    elbow    = np.array([0.2, 0.0, 0.0])
    wrist    = np.array([0.2, 0.3, 0.0])

    lm = {
        int(LM.LEFT_SHOULDER): shoulder,
        int(LM.LEFT_ELBOW):    elbow,
        int(LM.LEFT_WRIST):    wrist,
        int(LM.RIGHT_SHOULDER): shoulder,
        int(LM.RIGHT_ELBOW):    elbow,
        int(LM.RIGHT_WRIST):    wrist,
        int(LM.LEFT_HIP):       np.array([0.1, -0.05, 0.0]),
        int(LM.RIGHT_HIP):      np.array([-0.1, -0.05, 0.0]),
    }
    pose = PoseResult(valid=True, landmarks=lm,
                      visibility={i: 0.0 for i in lm})
    a = _mapper().compute(pose)
    assert a.valid
    # min_gain=0.05 ensures elbow_pitch gets at least 5% of raw swivel
    assert abs(a.l_elbow_pitch) > 0, \
        f"Floor gain should produce non-zero elbow_pitch, got {a.l_elbow_pitch:.4f}"


def test_mapper_works_without_visibility():
    """JointMapper hoạt động khi PoseResult.visibility rỗng (backward compat).

    visibility={} → vis.get(idx, 1.0) returns 1.0 for all joints.
    elbow_yaw (HINGE) không dùng gain → same value regardless of visibility.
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
        int(LM.LEFT_HIP):       np.array([0.1, -0.05, 0.0]),
        int(LM.RIGHT_HIP):      np.array([-0.1, -0.05, 0.0]),
    }
    # No visibility kwarg → defaults to {}
    pose = PoseResult(valid=True, landmarks=lm)
    a = _mapper().compute(pose)
    assert a.valid

    # Same result as explicit visibility=1.0 for all
    pose_full_vis = PoseResult(valid=True, landmarks=lm,
                               visibility={i: 1.0 for i in lm})
    a_full = _mapper().compute(pose_full_vis)
    # elbow_yaw (bend) doesn't use gain → same regardless of visibility
    assert abs(a.l_elbow_yaw - a_full.l_elbow_yaw) < 1e-9
    assert abs(a.r_elbow_yaw - a_full.r_elbow_yaw) < 1e-9
    assert abs(a.l_shoulder_roll - a_full.l_shoulder_roll) < 1e-9


# ------------------------------------------------------------------
# Body frame — tilt compensation
# ------------------------------------------------------------------

def test_arms_down_same_roll_with_body_tilt():
    """Tay thả xuống → shoulder_roll vẫn gần HOME dù người nghiêng trước 15°.

    Without body frame: arm appears tilted in world frame → wrong roll.
    With body frame: ua expressed relative to body → correct roll.
    """
    mapper = _mapper()

    # Upright: arms down
    upright = _pose()
    a_upright = mapper.compute(upright)
    assert a_upright.valid

    # Forward lean 15°: shoulders shift Z+ (toward camera), arms hang with body
    import math
    lean = math.radians(15)
    # Shoulder height from hips ≈ 0.34 in MP Y
    shd_h = 0.34
    dz = shd_h * math.sin(lean)
    dy = shd_h * (1.0 - math.cos(lean))

    # When leaning forward, Y_body tilts: arms hang along -Y_body in world
    # ua_world ≈ [0, -Y_body.y_component, -Y_body.z_component]
    # For 15° lean: ua_world ≈ [0, cos(lean), -sin(lean)] ≈ [0, 0.966, -0.259]

    leaning = _pose({
        int(LM.LEFT_HIP):       np.array([ 0.100, -0.050,  0.000]),
        int(LM.RIGHT_HIP):      np.array([-0.100, -0.050,  0.000]),
        int(LM.LEFT_SHOULDER):  np.array([ 0.170, -0.390 + dy, dz]),
        int(LM.RIGHT_SHOULDER): np.array([-0.170, -0.390 + dy, dz]),
        int(LM.LEFT_ELBOW):     np.array([ 0.170, -0.150 + dy + 0.24*math.cos(lean), dz - 0.24*math.sin(lean)]),
        int(LM.RIGHT_ELBOW):    np.array([-0.170, -0.150 + dy + 0.24*math.cos(lean), dz - 0.24*math.sin(lean)]),
        int(LM.LEFT_WRIST):     np.array([ 0.170,  0.080 + dy + 0.23*math.cos(lean), dz - 0.23*math.sin(lean)]),
        int(LM.RIGHT_WRIST):    np.array([-0.170,  0.080 + dy + 0.23*math.cos(lean), dz - 0.23*math.sin(lean)]),
    })
    a_leaning = mapper.compute(leaning)
    assert a_leaning.valid

    roll_diff_left  = abs(a_upright.l_shoulder_roll - a_leaning.l_shoulder_roll)
    roll_diff_right = abs(a_upright.r_shoulder_roll - a_leaning.r_shoulder_roll)

    assert roll_diff_left < 0.15, (
        f"Forward lean should not change shoulder_roll. "
        f"Upright: {a_upright.l_shoulder_roll:.3f}, Leaning: {a_leaning.l_shoulder_roll:.3f}"
    )
    assert roll_diff_right < 0.15, (
        f"Right roll diff: {roll_diff_right:.3f}"
    )


def test_tpose_same_roll_with_body_tilt():
    """T-pose vẫn giữ roll ≈ 0 dù người nghiêng trước 10°.

    Body frame compensates: arm T-pose direction stays at roll ≈ 0.
    """
    mapper = _mapper()

    # T-pose upright
    upright_t = _pose({
        int(LM.LEFT_ELBOW):  np.array([ 0.400, -0.390, 0.0]),
        int(LM.LEFT_WRIST):  np.array([ 0.600, -0.390, 0.0]),
        int(LM.RIGHT_ELBOW): np.array([-0.400, -0.390, 0.0]),
        int(LM.RIGHT_WRIST): np.array([-0.600, -0.390, 0.0]),
    })
    a_upright = mapper.compute(upright_t)
    assert a_upright.valid
    assert abs(a_upright.l_shoulder_roll) < 0.3

    # Forward lean 10°, T-pose arms
    import math
    lean = math.radians(10)
    shd_h = 0.34
    dz = shd_h * math.sin(lean)
    dy = shd_h * (1.0 - math.cos(lean))

    # In T-pose, arms point sideways (along X_body). X_body doesn't tilt when leaning forward.
    leaning_t = _pose({
        int(LM.LEFT_HIP):       np.array([ 0.100, -0.050,  0.000]),
        int(LM.RIGHT_HIP):      np.array([-0.100, -0.050,  0.000]),
        int(LM.LEFT_SHOULDER):  np.array([ 0.170, -0.390 + dy, dz]),
        int(LM.RIGHT_SHOULDER): np.array([-0.170, -0.390 + dy, dz]),
        int(LM.LEFT_ELBOW):     np.array([ 0.400, -0.390 + dy, dz]),
        int(LM.LEFT_WRIST):     np.array([ 0.600, -0.390 + dy, dz]),
        int(LM.RIGHT_ELBOW):    np.array([-0.400, -0.390 + dy, dz]),
        int(LM.RIGHT_WRIST):    np.array([-0.600, -0.390 + dy, dz]),
    })
    a_leaning = mapper.compute(leaning_t)
    assert a_leaning.valid

    roll_diff_left  = abs(a_upright.l_shoulder_roll - a_leaning.l_shoulder_roll)
    roll_diff_right = abs(a_upright.r_shoulder_roll - a_leaning.r_shoulder_roll)

    assert roll_diff_left < 0.20, (
        f"T-pose roll should be stable with forward lean. "
        f"Upright: {a_upright.l_shoulder_roll:.3f}, Leaning: {a_leaning.l_shoulder_roll:.3f}"
    )
    assert roll_diff_right < 0.20, (
        f"Right roll diff: {roll_diff_right:.3f}"
    )
