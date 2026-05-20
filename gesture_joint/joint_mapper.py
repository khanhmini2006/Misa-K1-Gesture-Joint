from __future__ import annotations
import math
from dataclasses import dataclass
import numpy as np


@dataclass
class JointAngles:
    l_shoulder_pitch: float = 0.0
    l_shoulder_roll:  float = -1.570
    l_elbow_pitch:    float = 0.0
    l_elbow_yaw:      float = 0.0
    r_shoulder_pitch: float = 0.0
    r_shoulder_roll:  float = +1.570
    r_elbow_pitch:    float = 0.0
    r_elbow_yaw:      float = 0.0
    valid:            bool  = False
