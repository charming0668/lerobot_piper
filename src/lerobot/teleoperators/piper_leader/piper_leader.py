from __future__ import annotations

import logging
from typing import Any

from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ...piper.common import PIPER_EE_KEYS, import_piper_sdk, read_ee_action, wait_for_piper_enable
from ..teleoperator import Teleoperator
from .config_piper_leader import PiperLeaderConfig

logger = logging.getLogger(__name__)


class PiperLeader(Teleoperator):
    config_class = PiperLeaderConfig
    name = "piper_leader"

    def __init__(self, config: PiperLeaderConfig):
        super().__init__(config)
        self.config = config
        C_PiperInterface_V2 = import_piper_sdk()
        self.piper = C_PiperInterface_V2(
            can_name=self.config.can_name,
            judge_flag=self.config.judge_flag,
            can_auto_init=True,
            start_sdk_joint_limit=self.config.start_sdk_joint_limit,
            start_sdk_gripper_limit=self.config.start_sdk_gripper_limit,
        )

    @property
    def action_features(self) -> dict[str, type]:
        return {key: float for key in PIPER_EE_KEYS}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.piper.get_connect_status()

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.piper.ConnectPort()
        self.piper.MasterSlaveConfig(self.config.master_slave_config, 0, 0, 0)
        wait_for_piper_enable(self.piper)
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
        return read_ee_action(self.piper)

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        return None

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        try:
            self.piper.DisablePiper()
        finally:
            self.piper.DisconnectPort()
        logger.info("%s disconnected.", self)
