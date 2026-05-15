"""Feedback controller for Booster K1 gesture imitation.

Layer 1: EMA state estimation - smooth noisy joint readings from LowStateSubscriber
Layer 2: Position error correction - prevent drift accumulation
Layer 3: Safety monitor - temperature, fall detection, torque limits

Usage:
    fb = FeedbackController(cfg_path='gesture_joint/configs/joint_limits.yaml')
    fb.start()                          # subscribe to LowState @ 50Hz

    # In control loop (10Hz):
    q_cmd = fb.correct(q_target)        # Layer 1+2: corrected command
    safe  = fb.is_safe()                # Layer 3: safety check
    if not safe:
        fb.get_fault()                  # reason string
    fb.stop()
"""
from __future__ import annotations
import threading
import time
import yaml
from dataclasses import dataclass, field

import numpy as np

try:
    from booster_robotics_sdk_python import (
        RobotClient, LowStateSubscriber, FallDownStateSubscriber,
    )
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False

# Arm joint indices in motor_state_parallel[]
ARM_JOINTS = list(range(2, 10))   # joints 2-9 (both arms)
HEAD_JOINTS = [0, 1]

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
    """3-layer feedback for gesture imitation.

    Layer 1 - EMA state estimation:
        Smooths noisy q readings from LowState (50Hz) with alpha=0.3.
        Provides clean q_actual for error computation.

    Layer 2 - Position error correction:
        Before sending command: q_cmd = q_target + gain * (q_target - q_actual)
        Prevents drift accumulation over time.
        gain=0.15: conservative - avoids oscillation at 10Hz control rate.

    Layer 3 - Safety monitor:
        Checks every LowState callback (50Hz):
          - Temperature > warn_temp (60C): log warning
          - Temperature > stop_temp (65C): set fault
          - |tau_est| > torque_limit: set fault
          - fall_down_state in {1,2}: set fault (IS_FALLING / HAS_FALLEN)
    """

    # Layer 1: EMA smoothing factor
    EMA_ALPHA = 0.3

    # Layer 2: error correction gain (conservative for 10Hz)
    CORRECTION_GAIN = 0.15

    # Layer 3: safety thresholds
    TEMP_WARN  = 60.0   # C
    TEMP_STOP  = 65.0   # C
    TORQUE_MAX = 25.0   # Nm (arm joints)

    def __init__(self, cfg_path: str = 'gesture_joint/configs/joint_limits.yaml',
                 ip: str = ''):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._cfg = cfg

        # State (updated by LowState callback at 50Hz)
        self._lock   = threading.Lock()
        self._state  = JointState()
        self._fault  = FAULT_NONE
        self._fall   = 0
        self._running = False

        # Layer 2: last target for error computation
        self._last_target = np.zeros(10)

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

    def correct(self, q_target: dict) -> dict:
        """Layer 1+2: Return corrected joint command.

        Args:
            q_target: dict mapping joint_idx (0-9) → target angle (rad)

        Returns:
            Corrected dict with same keys. If no valid state, returns q_target unchanged.
        """
        with self._lock:
            state = self._state

        if not state.valid:
            self._last_target = np.array([q_target.get(i, 0.0) for i in range(10)])
            return q_target

        corrected = {}
        for idx, target in q_target.items():
            if 0 <= idx < 10:
                q_act = float(state.q[idx])
                error = target - q_act
                # Layer 2: corrective delta proportional to error
                corrected[idx] = target + self.CORRECTION_GAIN * error
            else:
                corrected[idx] = target

        self._last_target = np.array([corrected.get(i, 0.0) for i in range(10)])
        return corrected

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

    def get_error(self, q_target: dict) -> dict:
        """Return position error per joint (target - actual)."""
        with self._lock:
            state = self._state
        if not state.valid:
            return {idx: 0.0 for idx in q_target}
        return {idx: q_target[idx] - float(state.q[idx])
                for idx in q_target if 0 <= idx < 10}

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
            self._fall = fall_state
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

    Simulates state = target (perfect tracking) with small Gaussian noise.
    Useful for verifying the feedback logic in simulation.
    """

    EMA_ALPHA = 0.3
    CORRECTION_GAIN = 0.15

    def __init__(self, noise_std: float = 0.02):
        self._noise = noise_std
        self._q_sim = np.zeros(10)
        self._q_sim[3] = -1.570   # left shoulder roll HOME
        self._q_sim[7] = +1.570   # right shoulder roll HOME
        self._fault = FAULT_NONE  # fault state (same as real controller)

    def start(self) -> None:
        print("[FeedbackCtrl] Dry-run mode (simulated perfect tracking + noise)")

    def stop(self) -> None:
        pass

    def correct(self, q_target: dict) -> dict:
        """Simulate: q_actual = q_target + noise, then apply correction."""
        corrected = {}
        for idx, target in q_target.items():
            if 0 <= idx < 10:
                # Simulate actual position: previous target + small noise
                q_act = self._q_sim[idx] + np.random.normal(0, self._noise)
                error = target - q_act
                corrected[idx] = target + self.CORRECTION_GAIN * error
                # Update simulated state
                self._q_sim[idx] = self.EMA_ALPHA * target + (1-self.EMA_ALPHA) * self._q_sim[idx]
            else:
                corrected[idx] = target
        return corrected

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

    def get_error(self, q_target: dict) -> dict:
        return {idx: q_target[idx] - self._q_sim[idx]
                for idx in q_target if 0 <= idx < 10}
