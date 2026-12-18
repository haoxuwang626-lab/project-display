from __future__ import annotations

import argparse
from pathlib import Path
import time

import cv2

from arm_demo.calibration import build_grasp_plan, load_calibration
from arm_demo.calibration import calibration_points, nearest_point
from arm_demo.camera_sources import MissingHp60cSdkError, capture_hp60c_sdk_frame
from arm_demo.serial_arm import SerialArm, find_ch340_port
from arm_demo.vision import detect_colored_object, draw_detection, load_color_config


POINT_NAMES = ("p1_left_top", "p5_center")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Pick a red block placed on p1_left_top or p5_center.")
    parser.add_argument("--send", action="store_true", help="Send commands to the arm. Without this flag, dry-run only.")
    parser.add_argument("--port", default="auto")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--calibration", type=Path, default=Path("calibration_points.json"))
    parser.add_argument("--color-config", type=Path, default=Path("color_thresholds.json"))
    parser.add_argument("--green-config", type=Path, default=Path("green_thresholds.json"))
    parser.add_argument("--save-debug", type=Path, default=Path("camera_captures/pick_p1_p5_detection.jpg"))
    return parser.parse_args()


def resolve_port(port_arg: str, send: bool) -> str:
    if port_arg != "auto":
        return port_arg
    if send:
        return find_ch340_port()
    return "DRY-RUN"


def filter_two_points(config: dict) -> dict:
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


def release_after_lift_steps(steps: list[tuple[str, dict[int, int], int]]) -> list[tuple[str, dict[int, int], int]]:
    output: list[tuple[str, dict[int, int], int]] = []
    gripper_open_steps = [step for step in steps if step[0] == "gripper_open"]
    if not gripper_open_steps:
        raise RuntimeError("Generated plan does not contain a gripper_open step.")
    gripper_open_step = gripper_open_steps[-1]
    lift_seen = False

    for label, moves, time_ms in steps:
        output.append((label, moves, time_ms))
        if label == "lift":
            lift_seen = True
            break

    if not lift_seen:
        raise RuntimeError("Generated plan does not contain a lift step.")

    output.append(("release_after_lift", gripper_open_step[1], gripper_open_step[2]))
    return output


def green_warning_steps(config: dict, x: int, y: int) -> tuple[str, list[tuple[str, dict[int, int], int]]]:
    points = calibration_points(config)
    point = nearest_point(points, x, y)
    base_pwm = point.lower_pwm.get(0, point.approach_pwm.get(0))
    if base_pwm is None:
        raise RuntimeError(f"Calibration point {point.name} does not contain channel 0 PWM.")
    left_pwm = max(500, base_pwm - 50)
    right_pwm = min(2500, base_pwm + 50)
    return point.name, [
        ("green_warning_left", {0: left_pwm}, 500),
        ("green_warning_right", {0: right_pwm}, 700),
        ("green_warning_center", {0: base_pwm}, 700),
    ]


def main() -> int:
    args = parse_args()
    started = time.perf_counter()
    arm = SerialArm(port=resolve_port(args.port, args.send), baud=args.baud, dry_run=not args.send)

    try:
        frames = capture_hp60c_sdk_frame()
    except MissingHp60cSdkError as exc:
        print(str(exc))
        return 2

    red_config = load_color_config(args.color_config)
    green_config = load_color_config(args.green_config)
    config = filter_two_points(load_calibration(args.calibration))

    red_detection = detect_colored_object(frames.rgb_bgr, red_config, frames.depth)
    green_detection = detect_colored_object(frames.rgb_bgr, green_config, frames.depth)
    if red_detection is not None and green_detection is not None:
        if green_detection.area > red_detection.area:
            detection = green_detection
            detected_color = "green"
        else:
            detection = red_detection
            detected_color = "red"
    elif red_detection is not None:
        detection = red_detection
        detected_color = "red"
    elif green_detection is not None:
        detection = green_detection
        detected_color = "green"
    else:
        detection = None
        detected_color = "none"

    debug_image = draw_detection(frames.rgb_bgr, detection)
    args.save_debug.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(args.save_debug), debug_image)
    print(f"debug_image={args.save_debug}")

    if args.show:
        cv2.imshow("pick_p1_p5_detection", debug_image)
        cv2.waitKey(0)
        cv2.destroyAllWindows()

    if detection is None:
        print("No target detected. No arm command sent.")
        return 1

    print(
        f"target_color={detected_color} "
        f"x={detection.center_x} y={detection.center_y} "
        f"area={detection.area:.0f} depth={detection.depth_value}"
    )
    if red_detection is not None:
        print(f"red_area={red_detection.area:.0f} red_x={red_detection.center_x} red_y={red_detection.center_y}")
    else:
        print("red_area=0")
    if green_detection is not None:
        print(f"green_area={green_detection.area:.0f} green_x={green_detection.center_x} green_y={green_detection.center_y}")
    else:
        print("green_area=0")

    if detected_color == "green":
        point_name, steps = green_warning_steps(config, detection.center_x, detection.center_y)
        print("red_target=not_found")
        print(f"green_target=found selected_calibration_point={point_name}")
        print(f"action=green_warning_pan steps={len(steps)} send={args.send}")
        motion_started = time.perf_counter()
        arm.run_steps(steps)
        print(
            "done "
            f"elapsed_s={time.perf_counter() - started:.2f} "
            f"motion_s={time.perf_counter() - motion_started:.2f} "
            f"sent={args.send}"
        )
        return 0

    plan = build_grasp_plan(config, detection.center_x, detection.center_y, allow_unverified=False)
    steps = release_after_lift_steps(plan.steps)
    print(f"selected_calibration_point={plan.point.name} verified={plan.point.verified}")
    print(f"allowed_points={','.join(POINT_NAMES)}")
    print(f"steps={len(steps)} send={args.send}")

    motion_started = time.perf_counter()
    arm.run_steps(steps)
    print(
        "done "
        f"elapsed_s={time.perf_counter() - started:.2f} "
        f"motion_s={time.perf_counter() - motion_started:.2f} "
        f"sent={args.send}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
