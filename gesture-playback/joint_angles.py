from __future__ import annotations
from dataclasses import dataclass


@dataclass
class JointAngles:
    """8-DOF arm angles for K1 Geek.

    HOME position: arms hanging down (l_shoulder_roll=-1.570, r_shoulder_roll=+1.570).
    valid=False means do not send this frame.
    """
    l_shoulder_pitch: float = 0.0
    l_shoulder_roll:  float = -1.570
    l_elbow_pitch:    float = 0.0
    l_elbow_yaw:      float = 0.0
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570
    r_elbow_pitch:    float = 0.0
    r_elbow_yaw:      float = 0.0
    valid: bool = True

    @classmethod
    def home(cls) -> "JointAngles":
        return cls()

    @classmethod
    def from_dict(cls, d: dict) -> "JointAngles":
        return cls(
            l_shoulder_pitch=d["l_shoulder_pitch"],
            l_shoulder_roll=d["l_shoulder_roll"],
            l_elbow_pitch=d["l_elbow_pitch"],
            l_elbow_yaw=d["l_elbow_yaw"],
            r_shoulder_pitch=d["r_shoulder_pitch"],
            r_shoulder_roll=d["r_shoulder_roll"],
            r_elbow_pitch=d["r_elbow_pitch"],
            r_elbow_yaw=d["r_elbow_yaw"],
            valid=True,
        )
