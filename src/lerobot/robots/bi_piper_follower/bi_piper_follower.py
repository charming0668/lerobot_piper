from __future__ import annotations

import logging
import time
from functools import cached_property
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ...piper.common import (
    DEFAULT_GRIPPER_RANGE_M,
    PIPER_EE_KEYS,
    get_gripper_range_m,
    import_piper_sdk,
    read_ee_action,
    send_ee_action,
    wait_for_piper_enable,
)
from ..robot import Robot
from .config_bi_piper_follower import BiPiperFollowerConfig

logger = logging.getLogger(__name__)


class BiPiperFollower(Robot):
    config_class = BiPiperFollowerConfig
    name = "bi_piper_follower"

    def __init__(self, config: BiPiperFollowerConfig):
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
        self.cameras = make_cameras_from_configs(config.cameras) if config.cameras else {}
        self.left_gripper_range_m = DEFAULT_GRIPPER_RANGE_M
        self.right_gripper_range_m = DEFAULT_GRIPPER_RANGE_M

    def _arm_features(self, prefix: str) -> dict[str, type]:
        return {f"{prefix}_{key}": float for key in PIPER_EE_KEYS}

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        features = self._arm_features("left") | self._arm_features("right")
        features.update({cam: (camera.height, camera.width, 3) for cam, camera in self.cameras.items()})
        return features

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._arm_features("left") | self._arm_features("right")

    @property
    def is_connected(self) -> bool:
        return self.left_arm.get_connect_status() and self.right_arm.get_connect_status() and all(
            cam.is_connected for cam in self.cameras.values()
        )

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
        self.left_arm.MotionCtrl_2(0x01, 0x00, self.config.control_speed, 0x00)
        self.right_arm.MotionCtrl_2(0x01, 0x00, self.config.control_speed, 0x00)
        self.left_arm.GripperCtrl(0, self.config.gripper_effort, 0x01, 0x00)
        self.right_arm.GripperCtrl(0, self.config.gripper_effort, 0x01, 0x00)

    def setup_motors(self) -> None:
        logger.info("%s does not require motor ID setup.", self)

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        obs = {f"left_{k}": v for k, v in read_ee_action(self.left_arm, gripper_range_m=self.left_gripper_range_m).items()}
        obs.update(
            {f"right_{k}": v for k, v in read_ee_action(self.right_arm, gripper_range_m=self.right_gripper_range_m).items()}
        )
        for cam_name, cam in self.cameras.items():
            start = time.perf_counter()
            obs[cam_name] = cam.async_read()
            logger.debug("%s read %s: %.1fms", self, cam_name, (time.perf_counter() - start) * 1e3)
        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        left_action = {k.removeprefix("left_"): v for k, v in action.items() if k.startswith("left_")}
        right_action = {k.removeprefix("right_"): v for k, v in action.items() if k.startswith("right_")}

        send_ee_action(
            self.left_arm,
            left_action,
            move_speed=self.config.control_speed,
            gripper_effort=self.config.gripper_effort,
            gripper_range_m=self.left_gripper_range_m,
        )
        send_ee_action(
            self.right_arm,
            right_action,
            move_speed=self.config.control_speed,
            gripper_effort=self.config.gripper_effort,
            gripper_range_m=self.right_gripper_range_m,
        )
        return {
            **{f"left_{k}": float(v) for k, v in left_action.items()},
            **{f"right_{k}": float(v) for k, v in right_action.items()},
        }

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        try:
            self.left_arm.DisablePiper()
            self.right_arm.DisablePiper()
        finally:
            self.left_arm.DisconnectPort()
            self.right_arm.DisconnectPort()
            for cam in self.cameras.values():
                cam.disconnect()
        logger.info("%s disconnected.", self)

