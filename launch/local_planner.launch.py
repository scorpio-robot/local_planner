# Copyright 2026 Lihan Chen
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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory("local_planner")

    # Create launch configuration variables
    config = LaunchConfiguration("config")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame")
    two_way_drive = LaunchConfiguration("two_way_drive")
    max_speed = LaunchConfiguration("max_speed")
    autonomy_mode = LaunchConfiguration("autonomy_mode")
    autonomy_speed = LaunchConfiguration("autonomy_speed")
    joy_to_speed_delay = LaunchConfiguration("joy_to_speed_delay")
    goal_x = LaunchConfiguration("goal_x")
    goal_y = LaunchConfiguration("goal_y")

    # Environment variables
    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )
    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # Declare launch arguments
    declare_config_cmd = DeclareLaunchArgument(
        "config",
        default_value="omniDir",
        description="Configuration file to use (omniDir or standard)",
    )

    declare_base_frame_cmd = DeclareLaunchArgument(
        "base_frame", default_value="base_link", description="Base frame of the robot"
    )

    declare_lidar_frame_cmd = DeclareLaunchArgument(
        "lidar_frame", default_value="mid360", description="Lidar frame of the robot"
    )

    declare_two_way_drive_cmd = DeclareLaunchArgument(
        "two_way_drive",
        default_value="false",
        description="Enable two-way drive",
    )

    declare_max_speed_cmd = DeclareLaunchArgument(
        "max_speed",
        default_value="0.875",
        description="Maximum speed of the robot",
    )

    declare_autonomy_mode_cmd = DeclareLaunchArgument(
        "autonomy_mode",
        default_value="false",
        description="Enable autonomy mode",
    )

    declare_autonomy_speed_cmd = DeclareLaunchArgument(
        "autonomy_speed",
        default_value="0.875",
        description="Autonomy speed",
    )

    declare_joy_to_speed_delay_cmd = DeclareLaunchArgument(
        "joy_to_speed_delay",
        default_value="2.0",
        description="Delay from joystick to speed command",
    )

    declare_goal_x_cmd = DeclareLaunchArgument(
        "goal_x", default_value="0.0", description="Goal X coordinate"
    )

    declare_goal_y_cmd = DeclareLaunchArgument(
        "goal_y", default_value="0.0", description="Goal Y coordinate"
    )

    # Local planner node
    local_planner_node = Node(
        package="local_planner",
        executable="local_planner_node",
        name="local_planner",
        output="screen",
        parameters=[
            os.path.join(pkg_dir, "config", f"{config.perform(None)}.yaml"),
            {
                "path_folder": os.path.join(pkg_dir, "paths"),
                "base_frame": base_frame,
                "lidar_frame": lidar_frame,
                "vehicle_length": 0.5,
                "vehicle_width": 0.5,
                "two_way_drive": True,
                "laser_voxel_size": 0.05,
                "terrain_voxel_size": 0.2,
                "use_terrain_analysis": True,
                "check_obstacle": True,
                "check_rot_obstacle": False,
                "adjacent_range": 3.5,
                "obstacle_height_threshold": 0.05,
                "ground_height_threshold": 0.05,
                "cost_height_threshold": 0.1,
                "cost_score": 0.02,
                "use_cost": False,
                "point_per_path_threshold": 2,
                "min_relative_z": -0.4,
                "max_relative_z": 0.3,
                "max_speed": max_speed,
                "direction_weight": 0.02,
                "direction_threshold": 90.0,
                "direction_to_vehicle": False,
                "path_scale": 0.875,
                "min_path_scale": 0.675,
                "path_scale_step": 0.1,
                "path_scale_by_speed": True,
                "min_path_range": 0.8,
                "path_range_step": 0.6,
                "path_range_by_speed": True,
                "path_crop_by_goal": True,
                "autonomy_mode": autonomy_mode,
                "autonomy_speed": autonomy_speed,
                "joy_to_speed_delay": joy_to_speed_delay,
                "joy_to_check_obstacle_delay": 5.0,
                "goal_clear_range": 0.35,
            },
        ],
    )

    # Path follower node
    path_follower_node = Node(
        package="local_planner",
        executable="path_follower_node",
        name="path_follower",
        output="screen",
        parameters=[
            os.path.join(pkg_dir, "config", f"{config.perform(None)}.yaml"),
            {
                "base_frame": base_frame,
                "lidar_frame": lidar_frame,
                "pub_skip_num": 1,
                "two_way_drive": two_way_drive,
                "look_ahead_distance": 0.5,
                "yaw_rate_gain": 7.5,
                "stop_yaw_rate_gain": 7.5,
                "max_yaw_rate": 45.0,
                "max_speed": max_speed,
                "max_acceleration": 2.0,
                "switch_time_threshold": 1.0,
                "direction_diff_threshold": 0.1,
                "stop_distance_threshold": 0.2,
                "slow_down_distance_threshold": 0.875,
                "use_inclination_rate_to_slow": False,
                "inclination_rate_threshold": 120.0,
                "slow_rate_1": 0.25,
                "slow_rate_2": 0.5,
                "slow_time_1": 2.0,
                "slow_time_2": 2.0,
                "use_inclination_to_stop": False,
                "inclination_threshold": 45.0,
                "stop_time": 5.0,
                "no_rotation_at_stop": False,
                "no_rotation_at_goal": True,
                "autonomy_mode": autonomy_mode,
                "autonomy_speed": autonomy_speed,
                "joy_to_speed_delay": joy_to_speed_delay,
            },
        ],
    )

    # Create launch description
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare launch arguments
    ld.add_action(declare_config_cmd)
    ld.add_action(declare_base_frame_cmd)
    ld.add_action(declare_lidar_frame_cmd)
    ld.add_action(declare_two_way_drive_cmd)
    ld.add_action(declare_max_speed_cmd)
    ld.add_action(declare_autonomy_mode_cmd)
    ld.add_action(declare_autonomy_speed_cmd)
    ld.add_action(declare_joy_to_speed_delay_cmd)
    ld.add_action(declare_goal_x_cmd)
    ld.add_action(declare_goal_y_cmd)

    # Add nodes
    ld.add_action(local_planner_node)
    ld.add_action(path_follower_node)

    return ld
