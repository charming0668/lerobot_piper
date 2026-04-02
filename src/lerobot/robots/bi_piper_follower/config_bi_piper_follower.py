from __future__ import annotations

from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots import RobotConfig


@RobotConfig.register_subclass("bi_piper_follower")
@dataclass(kw_only=True)
class BiPiperFollowerConfig(RobotConfig):
    left_arm_can_name: str = "can0"
    right_arm_can_name: str = "can1"
    judge_flag: bool = False
    start_sdk_joint_limit: bool = False
    start_sdk_gripper_limit: bool = False
    control_speed: int = 100
    gripper_effort: int = 1000
    master_slave_config: int = 0xFC
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

