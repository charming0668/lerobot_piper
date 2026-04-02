from __future__ import annotations

import time
from typing import Any

PIPER_EE_KEYS = ("x", "y", "z", "rx", "ry", "rz", "gripper")
DEFAULT_GRIPPER_RANGE_M = (0.0, 0.07)


def import_piper_sdk():
    try:
        from piper_sdk import C_PiperInterface_V2
    except ModuleNotFoundError as e:
        raise ModuleNotFoundError(
            "piper_sdk is not installed. Install it with `pip install python-can` and "
            "`pip install -e external/piper_sdk` before using Piper devices."
        ) from e

    return C_PiperInterface_V2


def get_gripper_range_m(interface, fallback: tuple[float, float] = DEFAULT_GRIPPER_RANGE_M) -> tuple[float, float]:
    try:
        gripper_min, gripper_max = interface.GetSDKGripperRangeParam()
        return float(gripper_min), float(gripper_max)
    except Exception:
        return fallback


def gripper_m_to_sdk_units(value_m: float) -> int:
    return round(value_m * 1_000_000.0)


def read_ee_action(
    interface,
    *,
    binary_gripper: bool = True,
    gripper_threshold_m: float | None = None,
    gripper_range_m: tuple[float, float] = DEFAULT_GRIPPER_RANGE_M,
) -> dict[str, float]:
    end_pose = interface.GetArmEndPoseMsgs().end_pose
    gripper = interface.GetArmGripperMsgs().gripper_state
    gripper_value_m = gripper.grippers_angle / 1_000_000.0
    gripper_min_m, gripper_max_m = gripper_range_m
    if gripper_threshold_m is None:
        gripper_threshold_m = (gripper_min_m + gripper_max_m) / 2.0
    if binary_gripper:
        gripper_value = 1.0 if gripper_value_m >= gripper_threshold_m else 0.0
    else:
        gripper_value = gripper_value_m
    return {
        "x": end_pose.X_axis / 1000.0,
        "y": end_pose.Y_axis / 1000.0,
        "z": end_pose.Z_axis / 1000.0,
        "rx": end_pose.RX_axis / 1000.0,
        "ry": end_pose.RY_axis / 1000.0,
        "rz": end_pose.RZ_axis / 1000.0,
        "gripper": gripper_value,
    }


def send_ee_action(
    interface,
    action: dict[str, Any],
    *,
    move_speed: int = 100,
    gripper_effort: int = 1000,
    control_mode: int = 0x01,
    move_mode: int = 0x00,
    binary_gripper: bool = True,
    gripper_range_m: tuple[float, float] = DEFAULT_GRIPPER_RANGE_M,
) -> None:
    interface.MotionCtrl_2(control_mode, move_mode, move_speed, 0x00)
    gripper_min_m, gripper_max_m = gripper_range_m
    if binary_gripper:
        gripper_target_m = gripper_max_m if float(action["gripper"]) >= 0.5 else gripper_min_m
    else:
        gripper_target_m = float(action["gripper"])
    interface.EndPoseCtrl(
        round(float(action["x"]) * 1000.0),
        round(float(action["y"]) * 1000.0),
        round(float(action["z"]) * 1000.0),
        round(float(action["rx"]) * 1000.0),
        round(float(action["ry"]) * 1000.0),
        round(float(action["rz"]) * 1000.0),
    )
    interface.GripperCtrl(
        abs(gripper_m_to_sdk_units(gripper_target_m)),
        gripper_effort,
        0x01,
        0x00,
    )


def wait_for_piper_enable(interface, retry_s: float = 0.01) -> None:
    while not interface.EnablePiper():
        time.sleep(retry_s)
