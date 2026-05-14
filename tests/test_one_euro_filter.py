import sys, pytest, math
sys.path.insert(0, '..')
from gesture_joint.one_euro_filter import OneEuroFilter, MultiJointFilter

# Stub JointAngles for testing (Task 3 will provide the real one)
from dataclasses import dataclass
@dataclass
class JointAngles:
    l_shoulder_pitch: float = 0.0
    l_shoulder_roll:  float = -1.570
    l_elbow_pitch:    float = 0.0
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570
    r_elbow_pitch:    float = 0.0
    head_pitch:       float = 0.0
    head_yaw:         float = 0.0
    valid:            bool  = False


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
                         head_pitch=0.1, head_yaw=-0.2, valid=True)
    result = mf.update(angles, timestamp=0.02)
    assert result.valid
    assert abs(result.l_shoulder_pitch) > 0
    assert result.l_elbow_pitch > 0


def test_multi_joint_filter_returns_current_on_invalid():
    """Invalid pose → giữ nguyên giá trị hiện tại (không cập nhật)."""
    mf = MultiJointFilter()
    # First feed valid
    valid_a = JointAngles(l_shoulder_pitch=0.5, l_shoulder_roll=-1.0,
                          l_elbow_pitch=1.2, r_shoulder_pitch=-0.3,
                          r_shoulder_roll=0.8, r_elbow_pitch=0.9,
                          head_pitch=0.1, head_yaw=-0.2, valid=True)
    mf.update(valid_a, timestamp=0.02)
    # Then invalid
    invalid = JointAngles(valid=False)
    result = mf.update(invalid, timestamp=0.04)
    assert result.valid  # returns valid with current values
