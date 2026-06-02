"""Wrapper for SDK ArmController.

SDK ArmJoint enum naming bug (verified from URDF K1_22dof.urdf):
  kLeftYaw=4   → URDF Left_Elbow_Pitch  (trục Y dọc bắp tay → TWIST/swivel)
  kLeftElbow=5 → URDF Left_Elbow_Yaw    (trục Z ⊥ bắp tay → HINGE/bend)
  kRightYaw=8  → URDF Right_Elbow_Pitch (trục Y dọc bắp tay → TWIST/swivel)
  kRightElbow=9 → URDF Right_Elbow_Yaw  (trục Z ⊥ bắp tay → HINGE/bend)

Feedback integration:
  JointController accepts an optional FeedbackController.
  When provided, each send() call checks safety before sending.
  PD correction is NOT applied — firmware handles PD internally (kp=60, kd=3).
"""
from __future__ import annotations
import yaml
from .joint_mapper import JointAngles

try:
    from booster_robotics_sdk_python import ChannelFactory
    # ArmController uses UpperBodyCustomControl internally
    from booster_robotics_sdk_python import ArmController as _SdkArm
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False


class JointController:
    """Send JointAngles to K1 via ArmController SDK.

    dry_run=True: print commands without sending (testing without robot).
    SDK indices:
      2=LeftShoulderPitch, 3=LeftShoulderRoll, 4=LeftElbowPitch(TWIST), 5=LeftElbowYaw(HINGE)
      6=RightShoulderPitch, 7=RightShoulderRoll, 8=RightElbowPitch(TWIST), 9=RightElbowYaw(HINGE)
    """

    _L_PITCH     = 2
    _L_ROLL      = 3
    _L_ELBOW     = 4   # kLeftYaw = Elbow Pitch
    _L_ELBOW_YAW = 5   # kLeftElbow = Elbow Yaw (forearm rotation)
    _R_PITCH     = 6
    _R_ROLL      = 7
    _R_ELBOW     = 8   # kRightYaw = Elbow Pitch
    _R_ELBOW_YAW = 9   # kRightElbow = Elbow Yaw

    def __init__(self, cfg_path: str = 'gesture_joint/configs/joint_limits.yaml',
                 ip: str = '', dry_run: bool = True,
                 feedback=None):
        """
        feedback: optional FeedbackController for safety monitoring.
                  If None, operates without safety checks.
        """
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._duration_ms = cfg['control']['duration_ms']
        self._dry_run = dry_run or not SDK_AVAILABLE
        self._feedback = feedback

        if not self._dry_run:
            ChannelFactory.Instance().Init(0, ip)
            self._arm = _SdkArm(ip)
        else:
            self._arm = None
            if not SDK_AVAILABLE:
                print("[JointCtrl] SDK not available - dry-run mode")

    def send(self, angles: JointAngles) -> bool:
        if not angles.valid:
            return False

        # Safety check before sending
        if self._feedback and not self._feedback.is_safe():
            fault = self._feedback.get_fault()
            print(f"[JointCtrl] SAFETY FAULT: {fault} - command blocked")
            return False

        if self._dry_run:
            print(f"[DRY] L p={angles.l_shoulder_pitch:+.2f} r={angles.l_shoulder_roll:+.2f} "
                  f"ep={angles.l_elbow_pitch:+.2f} ey={angles.l_elbow_yaw:+.2f} | "
                  f"R p={angles.r_shoulder_pitch:+.2f} r={angles.r_shoulder_roll:+.2f} "
                  f"ep={angles.r_elbow_pitch:+.2f} ey={angles.r_elbow_yaw:+.2f}")
            return True

        d = self._duration_ms
        ok = (self._arm
              .ControlArm(self._L_PITCH,     angles.l_shoulder_pitch, d)
              .ControlArm(self._L_ROLL,      angles.l_shoulder_roll,  d)
              .ControlArm(self._L_ELBOW,     angles.l_elbow_pitch,    d)
              .ControlArm(self._L_ELBOW_YAW, angles.l_elbow_yaw,      d)
              .ControlArm(self._R_PITCH,     angles.r_shoulder_pitch, d)
              .ControlArm(self._R_ROLL,      angles.r_shoulder_roll,  d)
              .ControlArm(self._R_ELBOW,     angles.r_elbow_pitch,    d)
              .ControlArm(self._R_ELBOW_YAW, angles.r_elbow_yaw,      d)
              .Finish())
        return ok

    def close(self) -> None:
        if self._arm:
            self._arm.Close()

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
