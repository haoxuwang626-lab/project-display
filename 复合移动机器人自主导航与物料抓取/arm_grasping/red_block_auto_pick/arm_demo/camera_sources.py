from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass(frozen=True)
class FrameSet:
    rgb_bgr: np.ndarray
    depth: np.ndarray | None


class MissingHp60cSdkError(RuntimeError):
    pass


def load_static_frames(rgb_path: Path, depth_path: Path | None) -> FrameSet:
    rgb = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
    if rgb is None:
        raise RuntimeError(f"Could not read RGB image: {rgb_path}")

    depth = None
    if depth_path is not None:
        depth = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
        if depth is None:
            raise RuntimeError(f"Could not read depth image: {depth_path}")
    return FrameSet(rgb_bgr=rgb, depth=depth)


def capture_opencv_frame(index: int, width: int = 1280, height: int = 720) -> FrameSet:
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open OpenCV camera index {index}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    try:
        ok = False
        frame = None
        for _ in range(20):
            ok, frame = cap.read()
            if ok and frame is not None:
                break
        if not ok or frame is None:
            raise RuntimeError(f"OpenCV camera index {index} opened but returned no frame")
        return FrameSet(rgb_bgr=frame, depth=None)
    finally:
        cap.release()


def capture_hp60c_sdk_frame() -> FrameSet:
    try:
        from arm_demo.hp60c_sdk import Hp60cSdkError, capture_hp60c_frame

        frames = capture_hp60c_frame()
        return FrameSet(rgb_bgr=frames.rgb_bgr, depth=frames.depth)
    except Hp60cSdkError as exc:
        raise MissingHp60cSdkError(str(exc)) from exc
