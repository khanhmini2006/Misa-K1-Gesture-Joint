"""Tests for FeedbackController (dry-run mode)."""
import sys, numpy as np, pytest
sys.path.insert(0, '..')
from gesture_joint.feedback_controller import (
    FeedbackController, FeedbackControllerDryRun, JointState,
    FAULT_NONE, FAULT_OVERHEAT, FAULT_FALL, FAULT_TORQUE,
)


def _ctrl():
    c = FeedbackControllerDryRun()
    c.start()
    return c


def test_is_safe_true_by_default():
    ctrl = _ctrl()
    assert ctrl.is_safe() is True
    assert ctrl.get_fault() == FAULT_NONE


def test_clear_fault():
    ctrl = FeedbackController.__new__(FeedbackController)
    ctrl._fault = FAULT_OVERHEAT
    ctrl._lock = __import__('threading').Lock()
    assert not ctrl.is_safe()
    ctrl.clear_fault()
    assert ctrl.is_safe()


def test_get_state_returns_joint_state():
    ctrl = _ctrl()
    s = ctrl.get_state()
    assert isinstance(s, JointState)
    assert s.valid is True
    assert len(s.q) == 10


def test_home_positions():
    ctrl = _ctrl()
    s = ctrl.get_state()
    assert abs(s.q[3] - (-1.570)) < 1e-6   # left shoulder roll HOME
    assert abs(s.q[7] - (+1.570)) < 1e-6   # right shoulder roll HOME


def test_safety_fault_constants():
    assert FAULT_OVERHEAT == "overheat"
    assert FAULT_FALL     == "fall_detected"
    assert FAULT_TORQUE   == "torque_exceeded"
    assert FAULT_NONE     == ""


def test_dry_run_always_safe():
    ctrl = FeedbackControllerDryRun()
    ctrl.start()
    assert ctrl.is_safe()
    assert ctrl.get_fault() == ""


def test_stop_does_not_raise():
    ctrl = _ctrl()
    ctrl.stop()  # should be a no-op
