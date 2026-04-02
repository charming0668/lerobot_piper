from __future__ import annotations

from dataclasses import dataclass

from lerobot.teleoperators import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("bi_piper_leader")
@dataclass(kw_only=True)
class BiPiperLeaderConfig(TeleoperatorConfig):
    left_arm_can_name: str = "can0"
    right_arm_can_name: str = "can1"
    judge_flag: bool = False
    start_sdk_joint_limit: bool = False
    start_sdk_gripper_limit: bool = False
    master_slave_config: int = 0xFA

