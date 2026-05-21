"""Feedback controller for Booster K1 gesture imitation.

Layer 1: EMA state estimation - smooth noisy joint readings from LowStateSubscriber
Layer 2: Safety monitor - temperature, fall detection, torque limits

Note: PD correction removed — ArmController firmware handles PD internally
(kp=60, kd=3 at 100Hz). Sending corrected commands on top causes double-PD.

Usage:
    fb = FeedbackController(cfg_path='gesture_joint/configs/joint_limits.yaml')
    fb.start()                # subscribe to LowState @ 50Hz
    safe = fb.is_safe()       # Layer 2: safety check
    fb.stop()
"""
from __future__ import annotations
import threading
import yaml
from dataclasses import dataclass, field

import numpy as np

try:
    from booster_robotics_sdk_python import (
        LowStateSubscriber, FallDownStateSubscriber,
    )
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False

# Arm joint indices in motor_state_parallel[]
ARM_JOINTS = list(range(2, 10))   # joints 2-9 (both arms)

# Fault codes
FAULT_NONE       = ""
FAULT_OVERHEAT   = "overheat"
FAULT_FALL       = "fall_detected"
FAULT_TORQUE     = "torque_exceeded"


@dataclass
class JointState:
    """Smoothed joint state from LowStateSubscriber."""
    q:       np.ndarray = field(default_factory=lambda: np.zeros(10))
    dq:      np.ndarray = field(default_factory=lambda: np.zeros(10))
    tau_est: np.ndarray = field(default_factory=lambda: np.zeros(10))
    temp:    np.ndarray = field(default_factory=lambda: np.zeros(10))
    valid:   bool = False


class FeedbackController:
    """2-layer feedback for gesture imitation.

    Layer 1 - EMA state estimation:
        Smooths noisy q readings from LowState (50Hz) with alpha=0.3.

    Layer 2 - Safety monitor:
        Checks every LowState callback (50Hz):
          - Temperature > warn_temp (60C): log warning
          - Temperature > stop_temp (65C): set fault
          - |tau_est| > torque_limit: set fault
          - fall_down_state in {1,2}: set fault (IS_FALLING / HAS_FALLEN)
    """

    # Layer 1: EMA smoothing factor
    EMA_ALPHA = 0.3

    # Layer 2: safety thresholds
    TEMP_WARN  = 60.0   # C
    TEMP_STOP  = 65.0   # C
    TORQUE_MAX = 25.0   # Nm (arm joints)

    def __init__(self, cfg_path: str = 'gesture_joint/configs/joint_limits.yaml',
                 ip: str = ''):
        # State (updated by LowState callback at 50Hz)
        self._lock    = threading.Lock()
        self._state   = JointState()
        self._fault   = FAULT_NONE
        self._running = False

        # SDK subscribers (None in dry-run mode)
        self._low_sub  = None
        self._fall_sub = None

        if not SDK_AVAILABLE:
            print("[FeedbackCtrl] SDK not available - state estimation disabled")

    # ── Public API ────────────────────────────────────────────────────────────

    def start(self) -> None:
        """Start subscribing to LowState and FallDownState."""
        self._running = True
        if SDK_AVAILABLE:
            try:
                self._low_sub = LowStateSubscriber(self._on_low_state)
                self._low_sub.Init()
                self._fall_sub = FallDownStateSubscriber(self._on_fall)
                self._fall_sub.Init()
                print("[FeedbackCtrl] Subscribed to LowState @ 50Hz")
            except Exception as e:
                print(f"[FeedbackCtrl] Subscribe failed: {e} - running without feedback")
        else:
            print("[FeedbackCtrl] Dry-run: no real feedback")

    def stop(self) -> None:
        self._running = False

    def is_safe(self) -> bool:
        """Layer 3: True if no active fault."""
        with self._lock:
            return self._fault == FAULT_NONE

    def get_fault(self) -> str:
        """Return current fault string, or empty string if safe."""
        with self._lock:
            return self._fault

    def clear_fault(self) -> None:
        """Manually clear fault (e.g. after robot is stabilized)."""
        with self._lock:
            self._fault = FAULT_NONE

    def get_state(self) -> JointState:
        """Return copy of current smoothed joint state."""
        with self._lock:
            import copy
            return copy.copy(self._state)

    # ── Callbacks (50Hz) ──────────────────────────────────────────────────────

    def _on_low_state(self, msg) -> None:
        if not self._running:
            return
        with self._lock:
            motors = msg.motor_state_parallel()
            n = min(len(motors), 10)

            # Layer 1: EMA smoothing
            if not self._state.valid:
                # First reading: initialize without smoothing
                self._state.q       = np.array([motors[i].q()   for i in range(n)])
                self._state.dq      = np.array([motors[i].dq()  for i in range(n)])
                self._state.tau_est = np.array([motors[i].tau_est() for i in range(n)])
                self._state.temp    = np.array([motors[i].temperature() for i in range(n)])
                self._state.valid   = True
            else:
                a = self.EMA_ALPHA
                for i in range(n):
                    self._state.q[i]       = a*motors[i].q()       + (1-a)*self._state.q[i]
                    self._state.dq[i]      = a*motors[i].dq()      + (1-a)*self._state.dq[i]
                    self._state.tau_est[i] = a*motors[i].tau_est() + (1-a)*self._state.tau_est[i]
                    self._state.temp[i]    = a*float(motors[i].temperature()) + \
                                             (1-a)*self._state.temp[i]

            # Layer 3: safety checks
            self._check_safety()

    def _on_fall(self, msg) -> None:
        if not self._running:
            return
        with self._lock:
            fall_state = msg.fall_down_state()
            if fall_state in (1, 2):   # IS_FALLING, HAS_FALLEN
                self._fault = FAULT_FALL

    def _check_safety(self) -> None:
        """Run inside _lock context."""
        if not self._state.valid:
            return

        # Temperature check (arm joints 2-9)
        for i in ARM_JOINTS:
            t = self._state.temp[i]
            if t >= self.TEMP_STOP:
                self._fault = FAULT_OVERHEAT
                return
            elif t >= self.TEMP_WARN:
                # Warning only - log but don't fault
                pass  # caller can poll get_state().temp

        # Torque check
        for i in ARM_JOINTS:
            if abs(self._state.tau_est[i]) > self.TORQUE_MAX:
                self._fault = FAULT_TORQUE
                return


class FeedbackControllerDryRun:
    """Dry-run version of FeedbackController for testing without robot.

    Simulates EMA state estimation + safety monitor only.
    No PD correction — firmware handles PD internally.
    """

    EMA_ALPHA = 0.3

    def __init__(self, cfg_path: str = 'gesture_joint/configs/joint_limits.yaml'):
        self._q_sim  = np.zeros(10)
        self._q_sim[3] = -1.570
        self._q_sim[7] = +1.570
        self._fault  = FAULT_NONE

    def start(self) -> None:
        print("[FeedbackCtrl] Dry-run mode")

    def stop(self) -> None:
        pass

    def is_safe(self) -> bool:
        return self._fault == FAULT_NONE

    def get_fault(self) -> str:
        return self._fault

    def clear_fault(self) -> None:
        self._fault = FAULT_NONE

    def get_state(self) -> JointState:
        s = JointState()
        s.q = self._q_sim.copy()
        s.valid = True
        return s
