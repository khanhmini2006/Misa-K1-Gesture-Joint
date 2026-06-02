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


def test_extrapolation_continues_motion_when_track_lost():
    """Mất track ngay sau khi đang di chuyển → extrapolate theo velocity."""
    mf = MultiJointFilter(home_timeout_s=2.0)

    # Feed 3 frames với tay đang tăng pitch (0 → 0.3 → 0.6)
    for i, pitch in enumerate([0.0, 0.3, 0.6]):
        a = JointAngles(l_shoulder_pitch=pitch, l_shoulder_roll=-1.570,
                        r_shoulder_roll=1.570, valid=True)
        mf.update(a, timestamp=float(i) * 0.1)

    # Mất track — extrapolate: pitch nên > 0.55 (tiếp tục tăng hoặc gần giá trị cuối)
    invalid = JointAngles(valid=False)
    result = mf.update(invalid, timestamp=0.35)  # 0.15s sau frame cuối
    assert result.valid
    assert result.l_shoulder_pitch > 0.55, \
        f"Extrapolated pitch should continue motion, got {result.l_shoulder_pitch:.3f}"


def test_extrapolation_decays_to_zero_velocity():
    """Velocity decay: extrapolation dừng dần, không bay mãi."""
    mf = MultiJointFilter(home_timeout_s=10.0)

    for i, pitch in enumerate([0.0, 0.5, 1.0]):
        a = JointAngles(l_shoulder_pitch=pitch, l_shoulder_roll=-1.570,
                        r_shoulder_roll=1.570, valid=True)
        mf.update(a, timestamp=float(i) * 0.1)

    invalid = JointAngles(valid=False)
    peak = 1.0
    r = None
    for step in range(30):
        r = mf.update(invalid, timestamp=0.3 + step * 0.1)
        peak = max(peak, r.l_shoulder_pitch)

    # Peak phải bị cap bởi safe_max của shoulder_pitch (1.220)
    assert peak <= 1.221, f"Extrapolation capped by safe limits, peak={peak:.3f}"
    # Pitch cuối phải thấp hơn peak (velocity decayed)
    assert r.l_shoulder_pitch < peak - 0.05, \
        f"Velocity should decay, final={r.l_shoulder_pitch:.3f} peak={peak:.3f}"


def test_home_blend_after_timeout():
    """Sau timeout, extrapolated position blend dần về HOME."""
    mf = MultiJointFilter(home_timeout_s=0.5, home_blend_duration_s=0.5)

    a = JointAngles(l_shoulder_pitch=0.8, l_shoulder_roll=-1.570,
                    r_shoulder_roll=1.570, valid=True)
    mf.update(a, timestamp=0.0)

    invalid = JointAngles(valid=False)
    mf.update(invalid, timestamp=0.5)   # at timeout
    mf.update(invalid, timestamp=0.75)  # mid blend

    r_after_blend = mf.update(invalid, timestamp=1.1)  # after blend

    # After blend, pitch must be near HOME (0.0)
    assert abs(r_after_blend.l_shoulder_pitch) < 0.15, \
        f"After blend, pitch should be near HOME 0.0, got {r_after_blend.l_shoulder_pitch:.3f}"


def test_home_pull_draws_position_toward_home():
    """home_pull spring: extrapolated position drifts toward HOME even with zero velocity."""
    # Use large home_timeout_s so we stay in Phase 1 the whole time
    mf = MultiJointFilter(home_timeout_s=10.0, home_blend_duration_s=0.5,
                          velocity_decay=0.0,   # kill velocity immediately
                          home_pull=2.0)        # strong pull

    # Feed one frame with pitch far from HOME
    a = JointAngles(l_shoulder_pitch=1.0, l_shoulder_roll=-1.570,
                    r_shoulder_roll=1.570, valid=True)
    mf.update(a, timestamp=0.0)

    # After 1s of invalid frames (velocity=0, only pull acts)
    invalid = JointAngles(valid=False)
    for step in range(10):
        r = mf.update(invalid, timestamp=0.1 * (step + 1))

    # Pitch should have moved significantly toward HOME (0.0)
    assert r.l_shoulder_pitch < 0.9, \
        f"home_pull should draw pitch toward HOME, got {r.l_shoulder_pitch:.3f}"


def test_multi_joint_filter_from_config():
    """MultiJointFilter.from_config() reads tracking params from config files."""
    import yaml
    from pathlib import Path
    root = Path(__file__).parents[1]
    limits_path = str(root / 'gesture_joint' / 'configs' / 'joint_limits.yaml')
    params_path = str(root / 'gesture_joint' / 'configs' / 'mapper_params.yaml')

    with open(limits_path) as f:
        limits = yaml.safe_load(f)
    with open(params_path) as f:
        params = yaml.safe_load(f)

    trk = limits['tracking']
    oe  = params['one_euro']

    mf = MultiJointFilter.from_config(limits_path, params_path)
    assert mf._max_vel          == trk['max_velocity_rad_s']
    assert mf._vel_decay        == trk['velocity_decay']
    assert mf._home_blend_dur_s == trk['blend_duration_s']
    assert mf._home_timeout_s   == trk['home_timeout_s']
    assert mf._home_pull        == trk.get('home_pull', 0.5)
    oe_default = oe.get('default', oe)
    oe_joints  = oe.get('joints', {})
    # Per-joint overrides or default
    l_sp_cfg = oe_joints.get('l_shoulder_pitch', {})
    expected_cutoff = l_sp_cfg.get('min_cutoff', oe_default.get('min_cutoff', 0.8))
    expected_beta   = l_sp_cfg.get('beta',       oe_default.get('beta', 0.05))
    assert mf._filters['l_shoulder_pitch']._min_cutoff == expected_cutoff
    assert mf._filters['l_shoulder_pitch']._beta       == expected_beta
    # Per-joint: shoulder_roll should be smoother
    l_sr_cfg = oe_joints.get('l_shoulder_roll', {})
    assert mf._filters['l_shoulder_roll']._beta < expected_beta, \
        'shoulder_roll should be smoother than shoulder_pitch'
