#!/usr/bin/env python

# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Dual-arm Piper end-effector recording example.

This script shows the final setup you asked for:
- dual-arm leader
- dual-arm follower
- head camera: Intel RealSense D435i
- wrist cameras: 2x Intel RealSense D405
- binary gripper state

Replace the CAN names and RealSense serial numbers before running on real hardware.
"""

from lerobot.cameras.realsense.configuration_realsense import RealSenseCameraConfig
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.datasets.pipeline_features import aggregate_pipeline_dataset_features, create_initial_features
from lerobot.datasets.utils import combine_feature_dicts
from lerobot.processor import make_default_processors
from lerobot.robots.bi_piper_follower.bi_piper_follower import BiPiperFollower
from lerobot.robots.bi_piper_follower.config_bi_piper_follower import BiPiperFollowerConfig
from lerobot.scripts.lerobot_record import record_loop
from lerobot.teleoperators.bi_piper_leader.bi_piper_leader import BiPiperLeader
from lerobot.teleoperators.bi_piper_leader.config_bi_piper_leader import BiPiperLeaderConfig
from lerobot.utils.control_utils import init_keyboard_listener
from lerobot.utils.utils import log_say
from lerobot.utils.visualization_utils import init_rerun

NUM_EPISODES = 20
FPS = 30
EPISODE_TIME_S = 60
RESET_TIME_S = 20
TASK_DESCRIPTION = "Dual-arm bimanual manipulation with Piper"
HF_REPO_ID = "<hf_username>/<dataset_repo_id>"
PUSH_TO_HUB = False


def build_camera_configs() -> dict[str, RealSenseCameraConfig]:
    # Replace these placeholders with the real serial numbers from:
    #   lerobot-find-cameras realsense
    return {
        "head": RealSenseCameraConfig(
            serial_number_or_name="<D435i_serial>",
            fps=FPS,
            width=640,
            height=480,
            use_depth=False,
        ),
        "left_wrist": RealSenseCameraConfig(
            serial_number_or_name="<left_D405_serial>",
            fps=FPS,
            width=640,
            height=480,
            use_depth=False,
        ),
        "right_wrist": RealSenseCameraConfig(
            serial_number_or_name="<right_D405_serial>",
            fps=FPS,
            width=640,
            height=480,
            use_depth=False,
        ),
    }


def main() -> None:
    camera_configs = build_camera_configs()

    robot_config = BiPiperFollowerConfig(
        id="bi_piper_follower_01",
        left_arm_can_name="can0",
        right_arm_can_name="can1",
        cameras=camera_configs,
        master_slave_config=0xFC,
        judge_flag=False,
        start_sdk_joint_limit=False,
        start_sdk_gripper_limit=False,
        control_speed=100,
        gripper_effort=1000,
    )
    teleop_config = BiPiperLeaderConfig(
        id="bi_piper_leader_01",
        left_arm_can_name="can2",
        right_arm_can_name="can3",
        master_slave_config=0xFA,
        judge_flag=False,
        start_sdk_joint_limit=False,
        start_sdk_gripper_limit=False,
    )

    robot = BiPiperFollower(robot_config)
    teleop = BiPiperLeader(teleop_config)

    teleop_action_processor, robot_action_processor, robot_observation_processor = make_default_processors()

    dataset = LeRobotDataset.create(
        repo_id=HF_REPO_ID,
        fps=FPS,
        features=combine_feature_dicts(
            aggregate_pipeline_dataset_features(
                pipeline=teleop_action_processor,
                initial_features=create_initial_features(action=robot.action_features),
                use_videos=True,
            ),
            aggregate_pipeline_dataset_features(
                pipeline=robot_observation_processor,
                initial_features=create_initial_features(observation=robot.observation_features),
                use_videos=True,
            ),
        ),
        robot_type=robot.name,
        use_videos=True,
        image_writer_threads=4,
    )

    robot.connect()
    teleop.connect()

    listener, events = init_keyboard_listener()
    init_rerun(session_name="bi_piper_record")

    try:
        episode_idx = 0
        while episode_idx < NUM_EPISODES and not events["stop_recording"]:
            log_say(f"Recording episode {episode_idx + 1} of {NUM_EPISODES}")

            record_loop(
                robot=robot,
                events=events,
                fps=FPS,
                teleop=teleop,
                dataset=dataset,
                control_time_s=EPISODE_TIME_S,
                single_task=TASK_DESCRIPTION,
                display_data=True,
                teleop_action_processor=teleop_action_processor,
                robot_action_processor=robot_action_processor,
                robot_observation_processor=robot_observation_processor,
            )

            if not events["stop_recording"] and (episode_idx < NUM_EPISODES - 1 or events["rerecord_episode"]):
                log_say("Resetting for the next episode")
                record_loop(
                    robot=robot,
                    events=events,
                    fps=FPS,
                    teleop=teleop,
                    control_time_s=RESET_TIME_S,
                    single_task=TASK_DESCRIPTION,
                    display_data=True,
                    teleop_action_processor=teleop_action_processor,
                    robot_action_processor=robot_action_processor,
                    robot_observation_processor=robot_observation_processor,
                )

            if events["rerecord_episode"]:
                events["rerecord_episode"] = False
                events["exit_early"] = False
                dataset.clear_episode_buffer()
                continue

            dataset.save_episode()
            episode_idx += 1
    finally:
        log_say("Stopping recording")
        robot.disconnect()
        teleop.disconnect()
        listener.stop()
        dataset.finalize()
        if PUSH_TO_HUB:
            dataset.push_to_hub()


if __name__ == "__main__":
    main()
