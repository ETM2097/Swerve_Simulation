#!/usr/bin/env python3
# Copyright 2026 ETM2097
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
Robot-centric elevation mapping for the swerve rover.

Runs alongside swerve_gazebo's simulation; it needs odom -> base_footprint and
the sensor clouds, nothing else.

Usage:
  ros2 launch swerve_terrain terrain_mapping.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('swerve_terrain')
    default_params = os.path.join(pkg_share, 'config', 'elevation_mapping.yaml')

    params_arg = DeclareLaunchArgument(
        'elevation_params', default_value=default_params,
        description='Path to the elevation mapping parameter file')

    elevation_mapping = Node(
        package='swerve_terrain',
        executable='elevation_mapping',
        name='elevation_mapping',
        output='screen',
        parameters=[LaunchConfiguration('elevation_params')],
    )

    return LaunchDescription([
        params_arg,
        elevation_mapping,
    ])
