"""Pose estimator — MediaPipe LIVE_STREAM async (v0.10+)."""
from __future__ import annotations
import os, time
import cv2, numpy as np, mediapipe as mp
from dataclasses import dataclass, field
from typing import Callable
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision

# Full model gives ~20% better landmark accuracy vs Lite (especially Z depth)
# Lite: 5.6MB, ~20-40ms on aarch64 | Full: 9.0MB, ~50-80ms | Heavy: 30MB, ~100-150ms
_DEFAULT_MODEL = os.path.join(
    os.path.dirname(__file__), "configs", "pose_landmarker_heavy.task"
)
_LITE_MODEL = os.path.join(
    os.path.dirname(__file__), "configs", "pose_landmarker_lite.task"
)

LM = mp_vision.PoseLandmark
REQUIRED_IDX = [int(x) for x in [
    LM.NOSE, LM.LEFT_EAR, LM.RIGHT_EAR,
    LM.LEFT_SHOULDER, LM.RIGHT_SHOULDER,
    LM.LEFT_ELBOW, LM.RIGHT_ELBOW,
    LM.LEFT_WRIST, LM.RIGHT_WRIST,
]]
# Bonus landmarks: included when visible, but don't invalidate pose if missing.
# Hips are used for body frame construction (degraded gracefully to identity).
BONUS_IDX = [int(LM.LEFT_HIP), int(LM.RIGHT_HIP)]
MIN_VISIBILITY = 0.35  # Full model has better confidence — can use lower threshold


@dataclass
class PoseResult:
    valid: bool
    landmarks: dict[int, np.ndarray]  # landmark_id → [x, y, z] world coords
    visibility: dict[int, float] = field(default_factory=dict)  # landmark_id → visibility [0,1]


class AsyncPoseEstimator:
    """Non-blocking MediaPipe PoseLandmarker (LIVE_STREAM + temporal tracking).

    submit() returns immediately. Result arrives via on_result_callback.
    MediaPipe auto-drops frames when busy — no queue buildup.
    """

    def __init__(self,
                 on_result_callback: Callable[[PoseResult, int], None],
                 input_width: int = 480,
                 input_height: int = 480,
                 min_detection_confidence: float = 0.4,
                 min_tracking_confidence: float = 0.4,
                 model_path: str = _DEFAULT_MODEL):
        self._w = input_width
        self._h = input_height
        self._cb = on_result_callback

        if not os.path.exists(model_path):
            raise FileNotFoundError(
                f"Model not found: {model_path}\n"
                "Download: wget -O gesture_joint/configs/pose_landmarker_lite.task "
                "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
                "pose_landmarker_full/float16/latest/pose_landmarker_full.task"
            )

        options = mp_vision.PoseLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=model_path),
            running_mode=mp_vision.RunningMode.LIVE_STREAM,
            num_poses=1,
            min_pose_detection_confidence=min_detection_confidence,
            min_pose_presence_confidence=min_detection_confidence,
            min_tracking_confidence=min_tracking_confidence,
            output_segmentation_masks=False,
            result_callback=self._on_mp_result,
        )
        self._landmarker = mp_vision.PoseLandmarker.create_from_options(options)

    def submit(self, bgr_frame: np.ndarray, timestamp_ms: int) -> None:
        """Non-blocking. MediaPipe drops frame internally if busy."""
        resized = cv2.resize(bgr_frame, (self._w, self._h))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        self._landmarker.detect_async(mp_image, timestamp_ms)

    def _on_mp_result(self, result, _output_image, timestamp_ms: int) -> None:
        if not result.pose_world_landmarks:
            self._cb(PoseResult(valid=False, landmarks={}, visibility={}), timestamp_ms)
            return
        wl = result.pose_world_landmarks[0]
        for idx in REQUIRED_IDX:
            if wl[idx].visibility < MIN_VISIBILITY:
                self._cb(PoseResult(valid=False, landmarks={}, visibility={}), timestamp_ms)
                return
        landmarks    = {idx: np.array([wl[idx].x, wl[idx].y, wl[idx].z])
                        for idx in REQUIRED_IDX}
        visibilities = {idx: float(wl[idx].visibility) for idx in REQUIRED_IDX}
        # Include bonus landmarks (hips) when visible enough for body frame
        for idx in BONUS_IDX:
            if wl[idx].visibility >= MIN_VISIBILITY:
                landmarks[idx]    = np.array([wl[idx].x, wl[idx].y, wl[idx].z])
                visibilities[idx] = float(wl[idx].visibility)
        self._cb(PoseResult(valid=True, landmarks=landmarks, visibility=visibilities), timestamp_ms)

    def close(self) -> None:
        self._landmarker.close()


class PoseEstimator:
    """Synchronous wrapper dùng trong sim (không cần async)."""

    def __init__(self, input_width=480, input_height=480,
                 min_detection_confidence=0.4, min_tracking_confidence=0.4,
                 model_path=_DEFAULT_MODEL):
        import threading
        self._result: PoseResult | None = None
        self._lock = threading.Lock()
        self._ts = 0
        self._est = AsyncPoseEstimator(
            on_result_callback=self._store,
            input_width=input_width, input_height=input_height,
            min_detection_confidence=min_detection_confidence,
            min_tracking_confidence=min_tracking_confidence,
            model_path=model_path,
        )

    def _store(self, r: PoseResult, ts: int) -> None:
        with self._lock:
            self._result = r

    def process(self, bgr_frame: np.ndarray) -> PoseResult:
        self._ts += 33
        self._est.submit(bgr_frame, self._ts)
        time.sleep(0.03)
        with self._lock:
            return self._result or PoseResult(valid=False, landmarks={})

    def close(self) -> None:
        self._est.close()
