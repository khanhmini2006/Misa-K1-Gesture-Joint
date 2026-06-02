"""Abstraction layer cho webcam và video file input."""

from __future__ import annotations
import cv2
import numpy as np
from dataclasses import dataclass
from typing import Iterator


@dataclass
class Frame:
    bgr: np.ndarray
    frame_idx: int
    timestamp_ms: float


class InputSource:
    """Iterator trả về Frame từ webcam hoặc video file.

    Usage:
        with InputSource("webcam") as src:
            for frame in src:
                process(frame.bgr)

        with InputSource("video.mp4") as src:
            for frame in src:
                process(frame.bgr)
    """

    def __init__(self, source: str, target_fps: float = 30.0,
                 crop_top_half: bool = False,
                 crop_region: tuple[float, float] | None = None,
                 speed: float = 1.0,
                 flip_webcam: bool = True):
        """
        crop_region: (y_start_ratio, y_end_ratio) — vd (0.2, 0.8)
        speed: tốc độ phát video (1.0=bình thường, 1.5=nhanh 1.5x, 2.0=2x)
        flip_webcam: flip ngang webcam (mirror mode) để trái-phải khớp cử chỉ
        """
        self._source = source
        self._target_fps = target_fps
        self._crop_region = crop_region
        self._crop = crop_top_half and crop_region is None
        self._speed = max(0.1, speed)
        self._cap: cv2.VideoCapture | None = None
        self._frame_idx = 0
        self._flip_webcam = flip_webcam

    def __enter__(self) -> "InputSource":
        if self._source == "webcam":
            self._cap = cv2.VideoCapture(0)
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self._cap.set(cv2.CAP_PROP_FPS, self._target_fps)
        else:
            self._cap = cv2.VideoCapture(self._source)

        if not self._cap.isOpened():
            raise RuntimeError(f"Cannot open input source: {self._source}")
        return self

    def __exit__(self, *_) -> None:
        if self._cap:
            self._cap.release()

    def __iter__(self) -> Iterator[Frame]:
        assert self._cap is not None
        while True:
            ret, frame = self._cap.read()
            if not ret:
                break
            if self._flip_webcam and self.is_webcam:
                frame = cv2.flip(frame, 1)
            h = frame.shape[0]
            if self._crop_region:
                y0 = int(h * self._crop_region[0])
                y1 = int(h * self._crop_region[1])
                frame = frame[y0:y1, :]
            elif self._crop:
                frame = frame[:h//2, :]
            ts = self._cap.get(cv2.CAP_PROP_POS_MSEC)
            yield Frame(bgr=frame, frame_idx=self._frame_idx, timestamp_ms=ts)
            self._frame_idx += 1

    @property
    def fps(self) -> float:
        if self._cap:
            fps = self._cap.get(cv2.CAP_PROP_FPS)
            return (fps if fps > 0 else self._target_fps) * self._speed
        return self._target_fps * self._speed

    @property
    def is_webcam(self) -> bool:
        return self._source == "webcam"
