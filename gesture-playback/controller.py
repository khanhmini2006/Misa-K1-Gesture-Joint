# gesture-playback/controller.py
from __future__ import annotations
import time
import yaml
from joint_angles import JointAngles

try:
    from booster_robotics_sdk_python import (
        ChannelFactory, B1LocoClient, B1LocoApiId,
        B1LowCmdPublisher, LowCmd, LowCmdType, MotorCmd, B1JointCnt,
    )
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False

# Arm joint indices in the 22-DOF array
_L_PITCH     = 2
_L_ROLL      = 3
_L_ELBOW     = 4   # kLeftElbowPitch (SDK naming bug: called kLeftYaw)
_L_ELBOW_YAW = 5   # kLeftElbowYaw   (SDK naming bug: called kLeftElbow)
_R_PITCH     = 6
_R_ROLL      = 7
_R_ELBOW     = 8   # kRightElbowPitch
_R_ELBOW_YAW = 9   # kRightElbowYaw

# PD gains matching ArmController firmware defaults (kp=60, kd=3)
_KP = 60.0
_KD = 3.0

# API ID for UpperBodyCustomControl (not exported in Python bindings)
_API_UPPER_BODY_CTRL = 2030


def _api(val: int) -> "B1LocoApiId":
    return B1LocoApiId(val)


class JointController:
    """Send JointAngles to K1 arm joints via UpperBodyCustomControl + B1LowCmdPublisher.

    Requires robot to be in kWalking mode (standing).
    Calls SendApiRequest(2030, start=true) to enable arm-only custom control,
    then publishes LowCmd with PARALLEL mode for arm joints only (weight=1).
    """

    def __init__(
        self,
        cfg_path: str = "configs/joint_limits.yaml",
        ip: str = "",
        dry_run: bool = False,
    ):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self._dry_run = dry_run or not SDK_AVAILABLE
        self._pub = None
        self._loco = None

        if not self._dry_run:
            ChannelFactory.Instance().Init(0)
            # Enable UpperBodyCustomControl
            self._loco = B1LocoClient()
            self._loco.Init()
            time.sleep(1.0)
            res = self._loco.SendApiRequest(_api(_API_UPPER_BODY_CTRL), '{"start": true}')
            print(f"[JointCtrl] UpperBodyCustomControl enable: result={res}")
            time.sleep(0.3)
            self._pub = B1LowCmdPublisher()
            self._pub.InitChannel()
            print("[JointCtrl] B1LowCmdPublisher ready")
        else:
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

        motor_cmds = [MotorCmd() for _ in range(B1JointCnt)]
        # All joints weight=0 by default (firmware ignores them)
        arm_targets = [
            (_L_PITCH,     angles.l_shoulder_pitch),
            (_L_ROLL,      angles.l_shoulder_roll),
            (_L_ELBOW,     angles.l_elbow_pitch),
            (_L_ELBOW_YAW, angles.l_elbow_yaw),
            (_R_PITCH,     angles.r_shoulder_pitch),
            (_R_ROLL,      angles.r_shoulder_roll),
            (_R_ELBOW,     angles.r_elbow_pitch),
            (_R_ELBOW_YAW, angles.r_elbow_yaw),
        ]
        for idx, q in arm_targets:
            motor_cmds[idx].q      = float(q)
            motor_cmds[idx].dq     = 0.0
            motor_cmds[idx].tau    = 0.0
            motor_cmds[idx].kp     = _KP
            motor_cmds[idx].kd     = _KD
            motor_cmds[idx].weight = 1.0  # firmware applies only weight=1 joints
        cmd = LowCmd()
        cmd.cmd_type = LowCmdType.PARALLEL
        cmd.motor_cmd = motor_cmds
        self._pub.Write(cmd)
        return True

    def close(self) -> None:
        if self._loco:
            try:
                self._loco.SendApiRequest(_api(_API_UPPER_BODY_CTRL), '{"start": false}')
            except Exception:
                pass

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
