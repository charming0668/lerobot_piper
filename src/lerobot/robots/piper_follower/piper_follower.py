from __future__ import annotations

import logging
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ...piper.common import PIPER_EE_KEYS, import_piper_sdk, read_ee_action, send_ee_action, wait_for_piper_enable
from ..robot import Robot
from .config_piper_follower import PiperFollowerConfig

logger = logging.getLogger(__name__)


class PiperFollower(Robot):
    config_class = PiperFollowerConfig
    name = "piper_follower"

    def __init__(self, config: PiperFollowerConfig):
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
        self.cameras = make_cameras_from_configs(config.cameras) if config.cameras else {}

    @property
    def observation_features(self) -> dict[str, type]:
        features = {key: float for key in PIPER_EE_KEYS}
        features.update({cam: (camera.height, camera.width, 3) for cam, camera in self.cameras.items()})
        return features

    @property
    def action_features(self) -> dict[str, type]:
        return {key: float for key in PIPER_EE_KEYS}

    @property
    def is_connected(self) -> bool:
        return self.piper.get_connect_status()

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.piper.ConnectPort()
        self.piper.MasterSlaveConfig(self.config.master_slave_config, 0, 0, 0)
        wait_for_piper_enable(self.piper)

        for cam in self.cameras.values():
            cam.connect()

        self.configure()
        logger.info("%s connected.", self)

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        logger.info("%s uses SDK-side calibration / zeroing. No LeRobot calibration file is required.", self)

    def configure(self) -> None:
        self.piper.MotionCtrl_2(0x01, 0x00, self.config.control_speed, 0x00)
        self.piper.GripperCtrl(0, self.config.gripper_effort, 0x01, 0x00)

    def setup_motors(self) -> None:
        logger.info("%s does not require motor ID setup.", self)

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        obs = read_ee_action(self.piper)
        for cam_name, cam in self.cameras.items():
            obs[cam_name] = cam.read()
        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        send_ee_action(
            self.piper,
            action,
            move_speed=self.config.control_speed,
            gripper_effort=self.config.gripper_effort,
        )
        return {k: float(action[k]) for k in PIPER_EE_KEYS}

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        try:
            self.piper.DisablePiper()
        finally:
            self.piper.DisconnectPort()
            for cam in self.cameras.values():
                cam.disconnect()
        logger.info("%s disconnected.", self)
