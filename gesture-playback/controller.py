# gesture-playback/controller.py
from __future__ import annotations
import yaml
from joint_angles import JointAngles

try:
    from booster_robotics_sdk_python import ChannelFactory
    from booster_robotics_sdk_python import ArmController as _SdkArm
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False

# SDK index mapping (naming bug: enum names do not match physical joints)
_L_PITCH     = 2
_L_ROLL      = 3
_L_ELBOW     = 4   # kLeftYaw  -> physically Left Elbow Pitch
_L_ELBOW_YAW = 5   # kLeftElbow -> physically Left Elbow Yaw
_R_PITCH     = 6
_R_ROLL      = 7
_R_ELBOW     = 8   # kRightYaw -> physically Right Elbow Pitch
_R_ELBOW_YAW = 9   # kRightElbow -> physically Right Elbow Yaw


class JointController:
    """Send JointAngles to K1 via SDK ArmController.

    dry_run=True: log commands, do NOT send to hardware.
    Automatically falls back to dry_run if SDK not installed.
    """

    def __init__(
        self,
        cfg_path: str = "configs/joint_limits.yaml",
        ip: str = "",
        dry_run: bool = False,
    ):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._duration_ms = cfg["control"]["duration_ms"]
        self._dry_run = dry_run or not SDK_AVAILABLE

        if not self._dry_run:
            ChannelFactory.Instance().Init(0, ip)
            self._arm = _SdkArm(ip)
        else:
            self._arm = None
            if not SDK_AVAILABLE:
                print("[JointCtrl] SDK not available -- dry-run mode")

    def send(self, angles: JointAngles) -> bool:
        if not angles.valid:
            return False
        if self._dry_run:
            print(
                f"[DRY] L p={angles.l_shoulder_pitch:+.3f} r={angles.l_shoulder_roll:+.3f} "
                f"ep={angles.l_elbow_pitch:+.3f} ey={angles.l_elbow_yaw:+.3f} | "
                f"R p={angles.r_shoulder_pitch:+.3f} r={angles.r_shoulder_roll:+.3f} "
                f"ep={angles.r_elbow_pitch:+.3f} ey={angles.r_elbow_yaw:+.3f}"
            )
            return True
        d = self._duration_ms
        ok = (
            self._arm
            .ControlArm(_L_PITCH,     angles.l_shoulder_pitch, d)
            .ControlArm(_L_ROLL,      angles.l_shoulder_roll,  d)
            .ControlArm(_L_ELBOW,     angles.l_elbow_pitch,    d)
            .ControlArm(_L_ELBOW_YAW, angles.l_elbow_yaw,      d)
            .ControlArm(_R_PITCH,     angles.r_shoulder_pitch, d)
            .ControlArm(_R_ROLL,      angles.r_shoulder_roll,  d)
            .ControlArm(_R_ELBOW,     angles.r_elbow_pitch,    d)
            .ControlArm(_R_ELBOW_YAW, angles.r_elbow_yaw,      d)
            .Finish()
        )
        return bool(ok)

    def close(self) -> None:
        if self._arm:
            self._arm.Close()

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
