from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json

import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    center_x: int
    center_y: int
    area: float
    bbox: tuple[int, int, int, int]
    depth_value: int | None


def load_color_config(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def make_mask(frame_bgr: np.ndarray, color_config: dict) -> np.ndarray:
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    mask_total = np.zeros(frame_bgr.shape[:2], dtype=np.uint8)
    for item in color_config["hsv_ranges"]:
        lower = np.array(item["lower"], dtype=np.uint8)
        upper = np.array(item["upper"], dtype=np.uint8)
        mask_total = cv2.bitwise_or(mask_total, cv2.inRange(hsv, lower, upper))

    kernel_size = int(color_config.get("morph_kernel", 5))
    kernel = np.ones((kernel_size, kernel_size), dtype=np.uint8)
    mask_total = cv2.morphologyEx(mask_total, cv2.MORPH_OPEN, kernel)
    mask_total = cv2.morphologyEx(mask_total, cv2.MORPH_CLOSE, kernel)
    return mask_total


def depth_at(depth_image: np.ndarray | None, x: int, y: int) -> int | None:
    if depth_image is None:
        return None
    if y < 0 or y >= depth_image.shape[0] or x < 0 or x >= depth_image.shape[1]:
        return None
    value = depth_image[y, x]
    if isinstance(value, np.ndarray):
        value = value[0]
    return int(value)


def detect_colored_object(
    frame_bgr: np.ndarray,
    color_config: dict,
    depth_image: np.ndarray | None = None,
) -> Detection | None:
    mask = make_mask(frame_bgr, color_config)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = float(color_config.get("min_area", 800))
    valid = [contour for contour in contours if cv2.contourArea(contour) >= min_area]
    if not valid:
        return None

    contour = max(valid, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    x, y, w, h = cv2.boundingRect(contour)
    moments = cv2.moments(contour)
    if moments["m00"] == 0:
        center_x = x + w // 2
        center_y = y + h // 2
    else:
        center_x = int(moments["m10"] / moments["m00"])
        center_y = int(moments["m01"] / moments["m00"])

    return Detection(
        center_x=center_x,
        center_y=center_y,
        area=area,
        bbox=(x, y, w, h),
        depth_value=depth_at(depth_image, center_x, center_y),
    )


def draw_detection(frame_bgr: np.ndarray, detection: Detection | None) -> np.ndarray:
    output = frame_bgr.copy()
    if detection is None:
        cv2.putText(output, "NO TARGET", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
        return output

    x, y, w, h = detection.bbox
    cv2.rectangle(output, (x, y), (x + w, y + h), (0, 255, 0), 2)
    cv2.circle(output, (detection.center_x, detection.center_y), 6, (255, 0, 0), -1)
    label = f"target=({detection.center_x},{detection.center_y}) area={detection.area:.0f}"
    if detection.depth_value is not None:
        label += f" depth={detection.depth_value}"
    cv2.putText(output, label, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return output

