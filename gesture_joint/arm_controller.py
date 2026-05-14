"""Wrapper cho SDK ArmController + B1LocoClient.RotateHead.

SDK ArmJoint enum naming bug (verified từ dof-map.md + URDF):
  kLeftYaw=4  → physically Left_Elbow_PITCH (SDK naming bug)
  kLeftElbow=5 → physically Left_Elbow_YAW (fixed=0)
  kRightYaw=8 → physically Right_Elbow_PITCH
  kRightElbow=9 → physically Right_Elbow_YAW (fixed=0)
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
      2=LeftPitch, 3=LeftRoll, 4=LeftElbowPitch, 6=RightPitch, 7=RightRoll, 8=RightElbowPitch
    """

    _L_PITCH  = 2
    _L_ROLL   = 3
    _L_ELBOW  = 4   # kLeftYaw in SDK = Elbow Pitch physically
    _R_PITCH  = 6
    _R_ROLL   = 7
    _R_ELBOW  = 8   # kRightYaw in SDK = Elbow Pitch physically

    def __init__(self, cfg_path: str = 'gesture_joint/configs/joint_limits.yaml',
                 ip: str = '', dry_run: bool = True):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._duration_ms = cfg['control']['duration_ms']
        self._dry_run = dry_run or not SDK_AVAILABLE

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

        if self._dry_run:
            print(f"[DRY] L pitch={angles.l_shoulder_pitch:+.3f} "
                  f"roll={angles.l_shoulder_roll:+.3f} "
                  f"elbow={angles.l_elbow_pitch:+.3f} | "
                  f"R pitch={angles.r_shoulder_pitch:+.3f} "
                  f"roll={angles.r_shoulder_roll:+.3f} "
                  f"elbow={angles.r_elbow_pitch:+.3f} | "
                  f"head yaw={angles.head_yaw:+.3f} pitch={angles.head_pitch:+.3f}")
            return True

        d = self._duration_ms
        ok = (self._arm
              .ControlArm(self._L_PITCH, angles.l_shoulder_pitch, d)
              .ControlArm(self._L_ROLL,  angles.l_shoulder_roll,  d)
              .ControlArm(self._L_ELBOW, angles.l_elbow_pitch,    d)
              .ControlArm(self._R_PITCH, angles.r_shoulder_pitch, d)
              .ControlArm(self._R_ROLL,  angles.r_shoulder_roll,  d)
              .ControlArm(self._R_ELBOW, angles.r_elbow_pitch,    d)
              .Finish())
        self._loco.RotateHead(angles.head_pitch, angles.head_yaw)
        return ok

    def close(self) -> None:
        if self._arm:
            self._arm.Close()

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
