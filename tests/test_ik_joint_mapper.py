"""Tests for IKJointMapper — IK-based wrist position → joint angles."""
import sys, math
import numpy as np
import pytest

sys.path.insert(0, '..')
from gesture_joint.ik_joint_mapper import IKJointMapper
from gesture_joint.joint_mapper import JointAngles
from gesture_joint.pose_estimator import PoseResult
from mediapipe.tasks.python.vision import PoseLandmark as LM


URDF = '/home/tdkhanh/Desktop/Booster/booster_assets/robots/K1/K1_22dof.urdf'
CFG  = 'gesture_joint/configs/joint_limits.yaml'


def _pose(lm_dict: dict) -> PoseResult:
    return PoseResult(valid=True, landmarks=lm_dict)


def _mapper():
    return IKJointMapper.from_config(CFG, urdf_path=URDF)


# Rest pose: tay thả xuống tự nhiên (dùng làm baseline cho rest-pose-relative)
_HANGING = {
    int(LM.LEFT_SHOULDER): np.array([0.0,  0.0, 0.0]),
    int(LM.LEFT_ELBOW):    np.array([0.0, -0.2, 0.0]),
    int(LM.LEFT_WRIST):    np.array([0.0, -0.4, 0.0]),
    int(LM.RIGHT_SHOULDER):np.array([0.0,  0.0, 0.0]),
    int(LM.RIGHT_ELBOW):   np.array([0.0, -0.2, 0.0]),
    int(LM.RIGHT_WRIST):   np.array([0.0, -0.4, 0.0]),
}


def _warm_mapper(rest_lm: dict = _HANGING, n: int = 40) -> IKJointMapper:
    """Tạo mapper đã hội tụ rest pose."""
    m = _mapper()
    for _ in range(n):
        m.compute(_pose(rest_lm))
    return m


def test_invalid_pose_returns_invalid():
    angles = _mapper().compute(PoseResult(valid=False, landmarks={}))
    assert not angles.valid


def test_arms_hanging_home_position():
    """Tay thả xuống = rest pose → delta=0 → robot ở HOME (roll ~-1.57 / +1.57)."""
    m = _warm_mapper()
    lm = _HANGING
    angles = m.compute(_pose(lm))
    assert angles.valid
    assert angles.l_shoulder_roll < -0.8, f"Expected arms-down roll, got {angles.l_shoulder_roll:.3f}"
    assert angles.r_shoulder_roll >  0.8, f"Expected arms-down roll, got {angles.r_shoulder_roll:.3f}"


def test_arms_tpose_roll_near_zero():
    """Từ rest=hanging, giơ ngang T-pose → roll tăng lên gần 0 (tay lên so với hanging)."""
    m = _warm_mapper()
    tpose = {
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.4, 0.0, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.4, 0.0, 0.0]),
    }
    angles = m.compute(_pose(tpose))
    assert angles.valid
    # T-pose từ hanging: roll tăng lên, phải lớn hơn HOME (-1.57) đáng kể
    assert angles.l_shoulder_roll > -1.0, f"T-pose roll should > -1.0, got {angles.l_shoulder_roll:.3f}"
    assert angles.r_shoulder_roll <  1.0, f"T-pose roll should < +1.0, got {angles.r_shoulder_roll:.3f}"


def test_arm_raised_overhead():
    """Từ rest=hanging, giơ tay thẳng lên → roll lớn (gần ±1.57)."""
    m = _warm_mapper()
    overhead = {
        int(LM.LEFT_SHOULDER): np.array([0.0,  0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0,  0.2, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0,  0.4, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0,  0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0,  0.2, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0,  0.4, 0.0]),
    }
    angles = m.compute(_pose(overhead))
    assert angles.valid
    assert angles.l_shoulder_roll > 1.2, f"Overhead: l_roll should >1.2, got {angles.l_shoulder_roll:.3f}"
    assert angles.r_shoulder_roll < -1.2, f"Overhead: r_roll should <-1.2, got {angles.r_shoulder_roll:.3f}"


def test_elbow_bent():
    """Gập khuỷu 90° → elbow_pitch > 0."""
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.2, 0.2, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.2, 0.2, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    assert angles.l_elbow_pitch > 0.3, f"Bent elbow should >0.3, got {angles.l_elbow_pitch:.3f}"


def test_output_within_safe_limits():
    """Mọi output phải nằm trong safe limits."""
    import yaml
    with open(CFG) as f:
        cfg = yaml.safe_load(f)
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, -0.3, 0.1]),
        int(LM.LEFT_ELBOW):    np.array([0.1, -0.15, 0.05]),
        int(LM.LEFT_WRIST):    np.array([0.2, -0.05, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, -0.3, 0.1]),
        int(LM.RIGHT_ELBOW):   np.array([-0.1, -0.15, 0.05]),
        int(LM.RIGHT_WRIST):   np.array([-0.2, -0.05, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    for name, val in [
        ('l_shoulder_pitch', angles.l_shoulder_pitch),
        ('l_shoulder_roll',  angles.l_shoulder_roll),
        ('l_elbow_pitch',    angles.l_elbow_pitch),
    ]:
        j = cfg['joints'][name]
        assert j['safe_min'] <= val <= j['safe_max'], \
            f"{name}={val:.3f} out of [{j['safe_min']}, {j['safe_max']}]"


def test_symmetry_mirrored_pose():
    """Tư thế đối xứng → l và r đối xứng gương."""
    lm = {
        int(LM.LEFT_SHOULDER): np.array([ 0.1, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([ 0.2, -0.1, 0.0]),
        int(LM.LEFT_WRIST):    np.array([ 0.3, -0.2, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([-0.1, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, -0.1, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.3, -0.2, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    assert abs(angles.l_shoulder_pitch - angles.r_shoulder_pitch) < 0.1
    assert abs(angles.l_shoulder_roll  + angles.r_shoulder_roll)  < 0.2
    assert abs(angles.l_elbow_pitch    - angles.r_elbow_pitch)    < 0.1


def test_tpose_pitch_near_zero():
    """T-pose: shoulder_pitch phải gần 0 (không phải 64° như khi dùng sai offset)."""
    lm = {
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.2, 0.0, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.4, 0.0, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([-0.2, 0.0, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([-0.4, 0.0, 0.0]),
    }
    angles = _mapper().compute(_pose(lm))
    assert angles.valid
    assert abs(angles.l_shoulder_pitch) < 0.3, \
        f"T-pose pitch should be ~0, got {angles.l_shoulder_pitch:.3f} rad ({math.degrees(angles.l_shoulder_pitch):.1f}deg)"
    assert abs(angles.r_shoulder_pitch) < 0.3, \
        f"T-pose pitch should be ~0, got {angles.r_shoulder_pitch:.3f} rad ({math.degrees(angles.r_shoulder_pitch):.1f}deg)"


def test_dynamic_arm_length_different_people():
    """Người tay ngắn (0.40m) và người tay dài (0.65m) cùng gesture → roll chênh lệch < 10°."""
    def _make_pose(arm_len: float):
        return _pose({
            int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
            int(LM.LEFT_ELBOW):    np.array([0.0, arm_len/2, 0.0]),
            int(LM.LEFT_WRIST):    np.array([0.0, arm_len, 0.0]),
            int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
            int(LM.RIGHT_ELBOW):   np.array([0.0, arm_len/2, 0.0]),
            int(LM.RIGHT_WRIST):   np.array([0.0, arm_len, 0.0]),
        })

    mapper_short = IKJointMapper.from_config(CFG, urdf_path=URDF)
    mapper_long  = IKJointMapper.from_config(CFG, urdf_path=URDF)

    # Feed nhiều frames để EMA hội tụ
    for _ in range(60):
        mapper_short.compute(_make_pose(0.40))
        mapper_long.compute(_make_pose(0.65))

    a_short = mapper_short.compute(_make_pose(0.40))
    a_long  = mapper_long.compute(_make_pose(0.65))

    assert a_short.valid and a_long.valid
    diff = abs(a_short.l_shoulder_roll - a_long.l_shoulder_roll)
    assert diff < math.radians(10), \
        f"Roll diff should < 10deg for same gesture, got {math.degrees(diff):.1f}deg"


def test_arm_length_ema_clamps_outlier():
    """Measurement outlier (0.10m) không thay đổi arm_len quá 5cm."""
    mapper = IKJointMapper.from_config(CFG, urdf_path=URDF)

    normal_pose = _pose({
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0, -0.25, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0, -0.50, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0, -0.25, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0, -0.50, 0.0]),
    })
    outlier_pose = _pose({
        int(LM.LEFT_SHOULDER): np.array([0.0, 0.0, 0.0]),
        int(LM.LEFT_ELBOW):    np.array([0.0, -0.05, 0.0]),
        int(LM.LEFT_WRIST):    np.array([0.0, -0.10, 0.0]),
        int(LM.RIGHT_SHOULDER):np.array([0.0, 0.0, 0.0]),
        int(LM.RIGHT_ELBOW):   np.array([0.0, -0.05, 0.0]),
        int(LM.RIGHT_WRIST):   np.array([0.0, -0.10, 0.0]),
    })

    # Hội tụ EMA
    for _ in range(30):
        mapper.compute(normal_pose)
    arm_before = mapper._arm_len_l

    # 1 frame outlier
    mapper.compute(outlier_pose)
    arm_after = mapper._arm_len_l

    assert abs(arm_after - arm_before) < 0.05, \
        f"Outlier changed arm_len too much: {arm_before:.3f} -> {arm_after:.3f}"
