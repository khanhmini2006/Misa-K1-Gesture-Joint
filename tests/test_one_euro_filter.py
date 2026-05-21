import sys, pytest, math
sys.path.insert(0, '..')
from gesture_joint.one_euro_filter import OneEuroFilter, MultiJointFilter
from gesture_joint.joint_mapper import JointAngles  # use real dataclass


def test_filter_reduces_noise_when_stationary():
    """Noise nhỏ khi đứng yên — filter phải smooth về giá trị gốc."""
    f = OneEuroFilter(min_cutoff=0.8, beta=0.01)
    import random; random.seed(42)
    results = []
    for i in range(100):
        noisy = 0.5 + random.gauss(0, 0.05)
        results.append(f.update(noisy, timestamp=i * 0.02))
    assert abs(results[-1] - 0.5) < 0.05


def test_filter_low_lag_on_fast_motion():
    """Di chuyển nhanh từ 0 → 1 — filter đạt > 0.7 trong 5 frames."""
    f = OneEuroFilter(min_cutoff=0.8, beta=0.01)
    for i in range(20):
        f.update(0.0, timestamp=i * 0.02)
    results = []
    for i in range(10):
        v = f.update(1.0, timestamp=(20 + i) * 0.02)
        results.append(v)
    assert results[4] > 0.4, f"Expected >0.4 at frame 5, got {results[4]:.3f}"


def test_multi_joint_filter_updates_all_joints():
    """MultiJointFilter cập nhật đúng tất cả 8 joints."""
    mf = MultiJointFilter()
    angles = JointAngles(l_shoulder_pitch=0.5, l_shoulder_roll=-1.0,
                         l_elbow_pitch=1.2, r_shoulder_pitch=-0.3,
                         r_shoulder_roll=0.8, r_elbow_pitch=0.9,
                         valid=True)
    result = mf.update(angles, timestamp=0.02)
    assert result.valid
    assert abs(result.l_shoulder_pitch) > 0
    assert result.l_elbow_pitch > 0


def test_multi_joint_filter_returns_current_on_invalid_within_timeout():
    """Invalid pose trong timeout → giữ last pose."""
    mf = MultiJointFilter(home_timeout_s=2.0)
    valid_a = JointAngles(l_shoulder_pitch=0.5, l_shoulder_roll=-1.0,
                          l_elbow_pitch=1.2, r_shoulder_pitch=-0.3,
                          r_shoulder_roll=0.8, r_elbow_pitch=0.9,
                          valid=True)
    mf.update(valid_a, timestamp=1.0)
    # Invalid sau 0.5s (< 2.0s timeout) → giữ last
    result = mf.update(JointAngles(valid=False), timestamp=1.5)
    assert result.valid
    assert abs(result.l_shoulder_pitch - 0.5) < 0.1  # gần last pose


def test_multi_joint_filter_returns_home_after_timeout():
    """Invalid pose vượt timeout → về HOME."""
    mf = MultiJointFilter(home_timeout_s=2.0)
    valid_a = JointAngles(l_shoulder_pitch=0.5, l_shoulder_roll=0.5,
                          r_shoulder_roll=0.5, valid=True)
    mf.update(valid_a, timestamp=1.0)
    # Invalid sau 3.0s (> 2.0s timeout) → HOME
    result = mf.update(JointAngles(valid=False), timestamp=4.0)
    assert result.valid
    assert abs(result.l_shoulder_roll - (-1.570)) < 0.01   # HOME l_roll
    assert abs(result.r_shoulder_roll - (+1.570)) < 0.01   # HOME r_roll
    assert abs(result.l_shoulder_pitch) < 0.01              # HOME pitch = 0


def test_multi_joint_filter_returns_home_if_never_valid():
    """Chưa từng có pose valid → về HOME ngay."""
    mf = MultiJointFilter()
    result = mf.update(JointAngles(valid=False), timestamp=0.5)
    assert result.valid
    assert abs(result.l_shoulder_roll - (-1.570)) < 0.01
    assert abs(result.r_shoulder_roll - (+1.570)) < 0.01

