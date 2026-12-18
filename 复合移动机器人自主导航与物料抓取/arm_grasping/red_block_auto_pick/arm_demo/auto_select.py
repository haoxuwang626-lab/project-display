from __future__ import annotations

import argparse
import math
from pathlib import Path
import time

import cv2

from arm_demo.calibration import GraspPlan, calibration_points, load_calibration, nearest_point
from arm_demo.camera_sources import MissingHp60cSdkError, capture_hp60c_sdk_frame
from arm_demo.serial_arm import SerialArm, find_ch340_port
from arm_demo.vision import Detection, detect_colored_object, draw_detection, load_color_config


POINT_NAMES = ("p1_left_top", "p5_center", "p9_right_bottom", "pr1", "pr2", "pr3")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Auto-select the nearest calibrated point and pick the red block.")
    parser.add_argument("--send", action="store_true", help="Send commands to the arm. Without this flag, dry-run only.")
    parser.add_argument("--port", default="auto")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--calibration", type=Path, default=Path("calibration_points.json"))
    parser.add_argument("--color-config", type=Path, default=Path("color_thresholds.json"))
    parser.add_argument("--save-debug", type=Path, default=Path("camera_captures/auto_select_detection.jpg"))
    return parser.parse_args()


def resolve_port(port_arg: str, send: bool) -> str:
    if port_arg != "auto":
        return port_arg
    if send:
        return find_ch340_port()
    return "DRY-RUN"


def filter_pick_points(config: dict) -> dict:
    filtered = dict(config)
    points = [item for item in config["points"] if item["name"] in POINT_NAMES]
    names = {item["name"] for item in points}
    missing = [name for name in POINT_NAMES if name not in names]
    if missing:
        raise RuntimeError(f"Missing calibration point(s): {', '.join(missing)}")
    unverified = [item["name"] for item in points if not item["verified"]]
    if unverified:
        raise RuntimeError(f"Unverified calibration point(s): {', '.join(unverified)}")
    filtered["points"] = points
    return filtered


def read_pwm_map(raw: dict) -> dict[int, int]:
    return {int(channel): int(pwm) for channel, pwm in raw.items()}


def startup_safe_open_steps(config: dict) -> list[tuple[str, dict[int, int], int]]:
    safe_open_pwm = read_pwm_map(config["poses"]["safe_pwm"])
    gripper_channel = config["channels"].get("gripper")
    open_pwm = config["gripper"].get("open_pwm")
    if gripper_channel is not None and open_pwm is not None:
        safe_open_pwm[int(gripper_channel)] = int(open_pwm)
    return [("startup_safe_open", safe_open_pwm, int(config["timing_ms"]["safe"]))]


def build_nearest_grasp_plan(config: dict, x: int, y: int) -> GraspPlan:
    point = nearest_point(calibration_points(config), x, y)
    if not point.verified:
        raise RuntimeError(f"Nearest calibration point '{point.name}' is not verified.")

    safe_pwm = read_pwm_map(config["poses"]["safe_pwm"])
    wrist_start_pwm = read_pwm_map(config["poses"].get("wrist_start_pwm", {}))
    lift_pwm = read_pwm_map(config["poses"]["lift_pwm"])
    gripper_channel = config["channels"].get("gripper")
    open_pwm = config["gripper"].get("open_pwm")
    closed_pwm = config["gripper"].get("closed_pwm")

    steps: list[tuple[str, dict[int, int], int]] = []
    if wrist_start_pwm:
        steps.append(("wrist_rotate_start", wrist_start_pwm, int(config["timing_ms"]["gripper"])))
    if gripper_channel is not None and open_pwm is not None:
        steps.append(("gripper_open_start", {int(gripper_channel): int(open_pwm)}, int(config["timing_ms"]["gripper"])))

    steps.extend(
        [
            ("safe", safe_pwm, int(config["timing_ms"]["safe"])),
            (f"approach:{point.name}", point.approach_pwm, int(config["timing_ms"]["approach"])),
            (f"lower:{point.name}", point.lower_pwm, int(config["timing_ms"]["lower"])),
        ]
    )

    if gripper_channel is not None and closed_pwm is not None:
        steps.append(("gripper_close", {int(gripper_channel): int(closed_pwm)}, int(config["timing_ms"]["gripper"])))
    if lift_pwm:
        steps.append(("lift", lift_pwm, int(config["timing_ms"]["lift"])))
    if gripper_channel is not None and open_pwm is not None:
        steps.append(("release_after_lift", {int(gripper_channel): int(open_pwm)}, int(config["timing_ms"]["gripper"])))

    return GraspPlan(point=point, steps=steps)


def describe_detection(detection: Detection | None) -> None:
    if detection is None:
        print("red_target=not_found")
        return
    print(
        "red_target=found "
        f"x={detection.center_x} y={detection.center_y} "
        f"area={detection.area:.0f} depth={detection.depth_value}"
    )


def print_point_distances(config: dict, x: int, y: int) -> None:
    for point in calibration_points(config):
        distance = math.hypot(point.image_x - x, point.image_y - y)
        print(f"distance_to_{point.name}={distance:.1f}")


def main() -> int:
    args = parse_args()
    started = time.perf_counter()
    arm = SerialArm(port=resolve_port(args.port, args.send), baud=args.baud, dry_run=not args.send)
    config = filter_pick_points(load_calibration(args.calibration))

    print("STEP startup_safe_open")
    startup_started = time.perf_counter()
    arm.run_steps(startup_safe_open_steps(config))
    print(f"startup_safe_s={time.perf_counter() - startup_started:.2f}")

    try:
        frames = capture_hp60c_sdk_frame()
    except MissingHp60cSdkError as exc:
        print(str(exc))
        return 2

    red_config = load_color_config(args.color_config)
    detection = detect_colored_object(frames.rgb_bgr, red_config, frames.depth)

    debug_image = draw_detection(frames.rgb_bgr, detection)
    args.save_debug.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(args.save_debug), debug_image)
    print(f"debug_image={args.save_debug}")

    if args.show:
        cv2.imshow("auto_select_detection", debug_image)
        cv2.waitKey(0)
        cv2.destroyAllWindows()

    describe_detection(detection)
    if detection is None:
        print("No red target detected. No arm command sent.")
        return 1

    print_point_distances(config, detection.center_x, detection.center_y)
    plan = build_nearest_grasp_plan(config, detection.center_x, detection.center_y)
    print(f"selected_calibration_point={plan.point.name} verified={plan.point.verified}")
    print(f"allowed_points={','.join(POINT_NAMES)}")
    print(f"steps={len(plan.steps)} send={args.send}")

    motion_started = time.perf_counter()
    arm.run_steps(plan.steps)
    print(
        "done "
        f"elapsed_s={time.perf_counter() - started:.2f} "
        f"motion_s={time.perf_counter() - motion_started:.2f} "
        f"sent={args.send}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
