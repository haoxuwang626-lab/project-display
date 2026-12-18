from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json
import math


@dataclass(frozen=True)
class CalibrationPoint:
    name: str
    image_x: int
    image_y: int
    verified: bool
    approach_pwm: dict[int, int]
    lower_pwm: dict[int, int]


@dataclass(frozen=True)
class GraspPlan:
    point: CalibrationPoint
    steps: list[tuple[str, dict[int, int], int]]


def _read_pwm_map(raw: dict) -> dict[int, int]:
    return {int(channel): int(pwm) for channel, pwm in raw.items()}


def load_calibration(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def calibration_points(config: dict) -> list[CalibrationPoint]:
    points: list[CalibrationPoint] = []
    for item in config["points"]:
        points.append(
            CalibrationPoint(
                name=item["name"],
                image_x=int(item["image_x"]),
                image_y=int(item["image_y"]),
                verified=bool(item.get("verified", False)),
                approach_pwm=_read_pwm_map(item["approach_pwm"]),
                lower_pwm=_read_pwm_map(item["lower_pwm"]),
            )
        )
    return points


def nearest_point(points: list[CalibrationPoint], x: int, y: int) -> CalibrationPoint:
    if not points:
        raise ValueError("calibration contains no points")
    return min(points, key=lambda point: math.hypot(point.image_x - x, point.image_y - y))


def _weighted_pwm(points: list[CalibrationPoint], x: int, y: int, attr: str) -> dict[int, int]:
    distances = [math.hypot(point.image_x - x, point.image_y - y) for point in points]
    for point, distance in zip(points, distances):
        if distance < 1e-6:
            return dict(getattr(point, attr))

    weights = [1.0 / (distance * distance) for distance in distances]
    total_weight = sum(weights)
    maps = [getattr(point, attr) for point in points]
    channels = set(maps[0])
    for pwm_map in maps[1:]:
        channels &= set(pwm_map)

    output: dict[int, int] = {}
    for channel in sorted(channels):
        value = sum(pwm_map[channel] * weight for pwm_map, weight in zip(maps, weights)) / total_weight
        output[channel] = int(round(value))
    return output


def mapped_point(points: list[CalibrationPoint], x: int, y: int, allow_unverified: bool) -> CalibrationPoint:
    usable = [point for point in points if allow_unverified or point.verified]
    if not usable:
        raise RuntimeError("No usable calibration points. Verify at least one point or pass --allow-unverified.")
    if len(usable) == 1:
        return usable[0]

    nearest = nearest_point(usable, x, y)
    return CalibrationPoint(
        name=f"mapped:{nearest.name}",
        image_x=x,
        image_y=y,
        verified=nearest.verified,
        approach_pwm=_weighted_pwm(usable, x, y, "approach_pwm"),
        lower_pwm=_weighted_pwm(usable, x, y, "lower_pwm"),
    )


def build_grasp_plan(config: dict, x: int, y: int, allow_unverified: bool) -> GraspPlan:
    point = mapped_point(calibration_points(config), x, y, allow_unverified)
    if not point.verified and not allow_unverified:
        raise RuntimeError(
            f"Nearest calibration point '{point.name}' is not verified. "
            "Edit calibration_points.json after physical calibration or pass --allow-unverified."
        )

    safe_pwm = _read_pwm_map(config["poses"]["safe_pwm"])
    wrist_start_pwm = _read_pwm_map(config["poses"].get("wrist_start_pwm", {}))
    lift_pwm = _read_pwm_map(config["poses"]["lift_pwm"])
    place_pwm = _read_pwm_map(config["poses"]["place_pwm"])
    gripper_channel = config["channels"].get("gripper")
    open_pwm = config["gripper"].get("open_pwm")
    closed_pwm = config["gripper"].get("closed_pwm")

    steps: list[tuple[str, dict[int, int], int]] = []

    if wrist_start_pwm:
        steps.append(("wrist_rotate_start", wrist_start_pwm, int(config["timing_ms"]["gripper"])))

    if gripper_channel is not None and open_pwm is not None:
        steps.append(("gripper_open_start", {int(gripper_channel): int(open_pwm)}, int(config["timing_ms"]["gripper"])))

    steps.extend([
        ("safe", safe_pwm, int(config["timing_ms"]["safe"])),
        (f"approach:{point.name}", point.approach_pwm, int(config["timing_ms"]["approach"])),
        (f"lower:{point.name}", point.lower_pwm, int(config["timing_ms"]["lower"])),
    ])

    if gripper_channel is not None and closed_pwm is not None:
        steps.append(("gripper_close", {int(gripper_channel): int(closed_pwm)}, int(config["timing_ms"]["gripper"])))
    else:
        print("GRIPPER skipped: channels.gripper or gripper.closed_pwm is null.")

    steps.extend(
        [
            ("lift", lift_pwm, int(config["timing_ms"]["lift"])),
            ("place", place_pwm, int(config["timing_ms"]["place"])),
        ]
    )

    if gripper_channel is not None and open_pwm is not None:
        steps.append(("gripper_open", {int(gripper_channel): int(open_pwm)}, int(config["timing_ms"]["gripper"])))

    return GraspPlan(point=point, steps=steps)
