"""Wrapper for SDK ArmController + B1LocoClient.RotateHead.

SDK ArmJoint enum naming bug (verified from dof-map.md + URDF):
  kLeftYaw=4   -> physically Left_Elbow_PITCH
  kLeftElbow=5 -> physically Left_Elbow_YAW
  kRightYaw=8  -> physically Right_Elbow_PITCH
  kRightElbow=9 -> physically Right_Elbow_YAW

Feedback integration (Layer 1+2+3):
  JointController accepts an optional FeedbackController.
  When provided, each send() call:
    - Checks safety (Layer 3): aborts if fault detected
    - Applies position error correction (Layer 2) before sending
"""
from __future__ import annotations
import yaml
from .joint_mapper import JointAngles

try:
    from booster_robotics_sdk_python import (
        B1LocoClient, ChannelFactory,
    )
    # ArmController uses UpperBodyCustomControl internally
    from booster_robotics_sdk_python import ArmController as _SdkArm
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False


class JointController:
    """Send JointAngles to K1 via ArmController SDK.

    dry_run=True: print commands without sending (testing without robot).
    SDK indices (NOT physical names due to SDK naming bug):
      2=LeftPitch, 3=LeftRoll, 4=LeftElbowPitch, 5=LeftElbowYaw
      6=RightPitch, 7=RightRoll, 8=RightElbowPitch, 9=RightElbowYaw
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
        feedback: optional FeedbackController instance for Layer 1+2+3.
                  If None, operates open-loop (original behavior).
        """
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._duration_ms = cfg['control']['duration_ms']
        self._dry_run = dry_run or not SDK_AVAILABLE
        self._feedback = feedback

        if not self._dry_run:
            ChannelFactory.Instance().Init(0, ip)
            self._arm = _SdkArm(ip)
            self._loco = B1LocoClient()
            self._loco.Init()
        else:
            self._arm = None
            self._loco = None
            if not SDK_AVAILABLE:
                print("[JointCtrl] SDK not available — dry-run mode")

    def send(self, angles: JointAngles) -> bool:
        if not angles.valid:
            return False

        # Layer 3: safety check before sending
        if self._feedback and not self._feedback.is_safe():
            fault = self._feedback.get_fault()
            print(f"[JointCtrl] SAFETY FAULT: {fault} — command blocked")
            return False

        # Layer 2: apply position error correction if feedback available
        if self._feedback:
            q_target = {
                self._L_PITCH:     angles.l_shoulder_pitch,
                self._L_ROLL:      angles.l_shoulder_roll,
                self._L_ELBOW:     angles.l_elbow_pitch,
                self._L_ELBOW_YAW: angles.l_elbow_yaw,
                self._R_PITCH:     angles.r_shoulder_pitch,
                self._R_ROLL:      angles.r_shoulder_roll,
                self._R_ELBOW:     angles.r_elbow_pitch,
                self._R_ELBOW_YAW: angles.r_elbow_yaw,
            }
            q_corrected = self._feedback.correct(q_target)
            import dataclasses
            angles = dataclasses.replace(angles,
                l_shoulder_pitch = q_corrected.get(self._L_PITCH,     angles.l_shoulder_pitch),
                l_shoulder_roll  = q_corrected.get(self._L_ROLL,      angles.l_shoulder_roll),
                l_elbow_pitch    = q_corrected.get(self._L_ELBOW,     angles.l_elbow_pitch),
                l_elbow_yaw      = q_corrected.get(self._L_ELBOW_YAW, angles.l_elbow_yaw),
                r_shoulder_pitch = q_corrected.get(self._R_PITCH,     angles.r_shoulder_pitch),
                r_shoulder_roll  = q_corrected.get(self._R_ROLL,      angles.r_shoulder_roll),
                r_elbow_pitch    = q_corrected.get(self._R_ELBOW,     angles.r_elbow_pitch),
                r_elbow_yaw      = q_corrected.get(self._R_ELBOW_YAW, angles.r_elbow_yaw),
            )

        if self._dry_run:
            print(f"[DRY] L p={angles.l_shoulder_pitch:+.2f} r={angles.l_shoulder_roll:+.2f} "
                  f"ep={angles.l_elbow_pitch:+.2f} ey={angles.l_elbow_yaw:+.2f} | "
                  f"R p={angles.r_shoulder_pitch:+.2f} r={angles.r_shoulder_roll:+.2f} "
                  f"ep={angles.r_elbow_pitch:+.2f} ey={angles.r_elbow_yaw:+.2f} | "
                  f"head y={angles.head_yaw:+.2f} p={angles.head_pitch:+.2f}")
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
        self._loco.RotateHead(angles.head_pitch, angles.head_yaw)
        return ok

    def close(self) -> None:
        if self._arm:
            self._arm.Close()

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
