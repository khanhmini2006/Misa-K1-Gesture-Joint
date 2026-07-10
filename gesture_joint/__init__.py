"""Gesture Imitation Joint-Based — Booster K1 Geek.

Pipeline: AsyncPoseEstimator → JointMapper → MultiJointFilter → JointController

Modules:
    pose_estimator  - MediaPipe LIVE_STREAM (AsyncPoseEstimator + PoseResult)
    joint_mapper    - Geometric atan2 → JointAngles (8 DOF)
    one_euro_filter - Adaptive per-joint smoother (MultiJointFilter)
    arm_controller  - SDK ArmController + RotateHead wrapper (JointController)
"""
from .joint_mapper import JointAngles
from .one_euro_filter import MultiJointFilter
from .pose_estimator import PoseEstimator, PoseResult, AsyncPoseEstimator
from .arm_controller import JointController
from .feedback_controller import FeedbackController, FeedbackControllerDryRun
