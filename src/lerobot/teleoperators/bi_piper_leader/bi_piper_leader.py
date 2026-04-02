from __future__ import annotations

import logging
from functools import cached_property
from typing import Any

from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ...piper.common import DEFAULT_GRIPPER_RANGE_M, PIPER_EE_KEYS, get_gripper_range_m, import_piper_sdk, read_ee_action, wait_for_piper_enable
from ..teleoperator import Teleoperator
from .config_bi_piper_leader import BiPiperLeaderConfig

logger = logging.getLogger(__name__)


class BiPiperLeader(Teleoperator):
    config_class = BiPiperLeaderConfig
    name = "bi_piper_leader"

    def __init__(self, config: BiPiperLeaderConfig):
        super().__init__(config)
        self.config = config
        C_PiperInterface_V2 = import_piper_sdk()
        self.left_arm = C_PiperInterface_V2(
            can_name=self.config.left_arm_can_name,
            judge_flag=self.config.judge_flag,
            can_auto_init=True,
            start_sdk_joint_limit=self.config.start_sdk_joint_limit,
            start_sdk_gripper_limit=self.config.start_sdk_gripper_limit,
        )
        self.right_arm = C_PiperInterface_V2(
            can_name=self.config.right_arm_can_name,
            judge_flag=self.config.judge_flag,
            can_auto_init=True,
            start_sdk_joint_limit=self.config.start_sdk_joint_limit,
            start_sdk_gripper_limit=self.config.start_sdk_gripper_limit,
        )
        self.left_gripper_range_m = DEFAULT_GRIPPER_RANGE_M
        self.right_gripper_range_m = DEFAULT_GRIPPER_RANGE_M

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {f"left_{key}": float for key in PIPER_EE_KEYS} | {
            f"right_{key}": float for key in PIPER_EE_KEYS
        }

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.left_arm.get_connect_status() and self.right_arm.get_connect_status()

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.left_arm.ConnectPort()
        self.right_arm.ConnectPort()
        self.left_arm.MasterSlaveConfig(self.config.master_slave_config, 0, 0, 0)
        self.right_arm.MasterSlaveConfig(self.config.master_slave_config, 0, 0, 0)
        wait_for_piper_enable(self.left_arm)
        wait_for_piper_enable(self.right_arm)
        self.left_gripper_range_m = get_gripper_range_m(self.left_arm)
        self.right_gripper_range_m = get_gripper_range_m(self.right_arm)
        self.configure()
        logger.info("%s connected.", self)

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        logger.info("%s uses SDK-side calibration / zeroing. No LeRobot calibration file is required.", self)

    def configure(self) -> None:
        return None

    def setup_motors(self) -> None:
        logger.info("%s does not require motor ID setup.", self)

    def get_action(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        action = {f"left_{k}": v for k, v in read_ee_action(self.left_arm, gripper_range_m=self.left_gripper_range_m).items()}
        action.update(
            {f"right_{k}": v for k, v in read_ee_action(self.right_arm, gripper_range_m=self.right_gripper_range_m).items()}
        )
        return action

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        return None

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        try:
            self.left_arm.DisablePiper()
            self.right_arm.DisablePiper()
        finally:
            self.left_arm.DisconnectPort()
            self.right_arm.DisconnectPort()
        logger.info("%s disconnected.", self)

