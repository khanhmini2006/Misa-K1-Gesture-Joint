"""Tests for FeedbackController (dry-run mode)."""
import sys, math, numpy as np, pytest
sys.path.insert(0, '..')
from gesture_joint.feedback_controller import (
    FeedbackController, FeedbackControllerDryRun, JointState,
    FAULT_NONE, FAULT_OVERHEAT, FAULT_FALL, FAULT_TORQUE,
)


def _ctrl():
    c = FeedbackControllerDryRun(noise_std=0.0)  # zero noise for deterministic tests
    c.start()
    return c


def test_correct_returns_same_keys():
    ctrl = _ctrl()
    q = {2: 0.5, 3: -1.0, 4: 0.8, 6: -0.3, 7: 0.9, 8: 0.5}
    result = ctrl.correct(q)
    assert set(result.keys()) == set(q.keys())


def test_correction_reduces_error():
    """With noise_std=0 (perfect sim): correction should not change target much."""
    ctrl = FeedbackControllerDryRun(noise_std=0.0)
    ctrl.start()
    q = {2: 0.5, 3: -1.2}
    # First call: q_sim starts at 0 for joint 2
    result = ctrl.correct(q)
    # Error = 0.5 - 0.0 = 0.5, correction = 0.5 + 0.15*0.5 = 0.575
    assert abs(result[2] - 0.575) < 0.01


def test_correction_converges_over_steps():
    """Repeated calls with same target: error should decrease each step."""
    ctrl = FeedbackControllerDryRun(noise_std=0.0)
    ctrl.start()
    q = {2: 1.0}
    errors = []
    for _ in range(10):
        result = ctrl.correct(q)
        state = ctrl.get_state()
        errors.append(abs(q[2] - state.q[2]))
    # Error should generally decrease
    assert errors[-1] < errors[0]


def test_is_safe_true_by_default():
    ctrl = _ctrl()
    assert ctrl.is_safe() is True
    assert ctrl.get_fault() == FAULT_NONE


def test_clear_fault():
    """Test fault/clear on real FeedbackController (no SDK needed)."""
    ctrl = FeedbackController.__new__(FeedbackController)
    ctrl._fault = FAULT_OVERHEAT
    ctrl._lock = __import__('threading').Lock()
    assert not ctrl.is_safe()
    ctrl.clear_fault()
    assert ctrl.is_safe()


def test_get_error_returns_dict():
    ctrl = _ctrl()
    q = {2: 0.5, 3: -1.0}
    errs = ctrl.get_error(q)
    assert 2 in errs and 3 in errs
    # With zero noise and initial q_sim=0 for joint 2: error = 0.5
    assert abs(errs[2] - 0.5) < 0.01


def test_safety_fault_constants():
    assert FAULT_OVERHEAT == "overheat"
    assert FAULT_FALL     == "fall_detected"
    assert FAULT_TORQUE   == "torque_exceeded"
    assert FAULT_NONE     == ""


def test_layer1_ema_smoothing():
    """EMA: after many steps with same input, output should converge."""
    ctrl = FeedbackControllerDryRun(noise_std=0.0)
    ctrl.start()
    q = {2: 1.0}
    for _ in range(50):
        ctrl.correct(q)
    state = ctrl.get_state()
    # q_sim should be close to 1.0 after many EMA steps
    assert abs(state.q[2] - 1.0) < 0.05


def test_dry_run_always_safe():
    ctrl = FeedbackControllerDryRun()
    ctrl.start()
    assert ctrl.is_safe()
    assert ctrl.get_fault() == ""
