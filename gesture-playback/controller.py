# gesture-playback/controller.py
from __future__ import annotations
import time
import yaml
from joint_angles import JointAngles

try:
    from booster_robotics_sdk_python import (
        ChannelFactory, B1LowCmdPublisher, LowCmd, LowCmdType,
        MotorCmd, B1JointCnt,
    )
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False

# Arm joint indices in the 22-DOF array (0-based)
# 0-1: head, 2-9: arms, 10: waist, 11-22: legs
_L_PITCH     = 2   # left shoulder pitch
_L_ROLL      = 3   # left shoulder roll
_L_ELBOW     = 4   # left elbow pitch
_L_ELBOW_YAW = 5   # left elbow yaw
_R_PITCH     = 6   # right shoulder pitch
_R_ROLL      = 7   # right shoulder roll
_R_ELBOW     = 8   # right elbow pitch
_R_ELBOW_YAW = 9   # right elbow yaw

# PD gains for arm joints (from SDK example)
_KP = {2: 40., 3: 50., 4: 20., 5: 10., 6: 40., 7: 50., 8: 20., 9: 10.}
_KD = {2: 0.5, 3: 1.5, 4: 0.2, 5: 0.2, 6: 0.5, 7: 1.5, 8: 0.2, 9: 0.2}


class JointController:
    """Send JointAngles to K1 via B1LowCmdPublisher (SERIAL mode, arm only).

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
        self._hz = cfg["control"].get("hz", 10)
        self._dry_run = dry_run or not SDK_AVAILABLE
        self._pub = None

        if not self._dry_run:
            ChannelFactory.Instance().Init(0, ip)
            self._pub = B1LowCmdPublisher()
            self._pub.InitChannel()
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

        targets = {
            _L_PITCH:     angles.l_shoulder_pitch,
            _L_ROLL:      angles.l_shoulder_roll,
            _L_ELBOW:     angles.l_elbow_pitch,
            _L_ELBOW_YAW: angles.l_elbow_yaw,
            _R_PITCH:     angles.r_shoulder_pitch,
            _R_ROLL:      angles.r_shoulder_roll,
            _R_ELBOW:     angles.r_elbow_pitch,
            _R_ELBOW_YAW: angles.r_elbow_yaw,
        }
        motor_cmds = [MotorCmd() for _ in range(B1JointCnt)]
        low_cmd = LowCmd()
        low_cmd.cmd_type = LowCmdType.SERIAL
        for idx, q in targets.items():
            motor_cmds[idx].q   = q
            motor_cmds[idx].dq  = 0.0
            motor_cmds[idx].tau = 0.0
            motor_cmds[idx].kp  = _KP[idx]
            motor_cmds[idx].kd  = _KD[idx]
        low_cmd.motor_cmd = motor_cmds
        self._pub.Write(low_cmd)
        return True

    def close(self) -> None:
        pass

    def __enter__(self): return self
    def __exit__(self, *_): self.close()
