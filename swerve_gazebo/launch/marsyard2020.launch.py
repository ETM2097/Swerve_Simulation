#!/usr/bin/env python3
"""
Swerve robot on the ERC marsyard2020 terrain.

Usage:
  ros2 launch swerve_gazebo marsyard2020.launch.py
  ros2 launch swerve_gazebo marsyard2020.launch.py use_nav:=false   # world + sensors only
  ros2 launch swerve_gazebo marsyard2020.launch.py use_teleop:=true  # world + sensors + teleop
  ros2 launch swerve_gazebo marsyard2020.launch.py spawn_x:=12.0 spawn_y:=-5.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# name, default, choices (None for free-form), description
FORWARDED_ARGUMENTS = [
    ('rviz', 'true', ['true', 'false'],
     'Launch RViz'),
    ('headless', 'false', ['true', 'false'],
     'Run the Gazebo server only (no GUI)'),
    ('use_nav', 'true', ['true', 'false'],
     'Launch Nav2 + SLAM'),
    ('use_teleop', 'false', ['true', 'false'],
     'Launch teleop_twist_keyboard'),
    ('use_rtabmap_viz', 'false', ['true', 'false'],
     'Launch RTAB-Map visualization node'),
    ('slam_backend', 'rtabmap', ['rtabmap', 'fastlio'],
     'SLAM backend: rtabmap (EKF+RTAB-Map) or fastlio (FAST-LIO2+RTAB-Map)'),
    ('use_mola_odometry', 'true', ['true', 'false'],
     'Fuse MOLA-LO lidar-inertial odometry in the EKF'),
    ('use_visual_odometry', 'false', ['true', 'false'],
     'Run rgbd_odometry on the front ZED 2 (diagnostic only, not fused)'),
    ('rtabmap_profile', 'mars', ['default', 'mars'],
     'RTAB-Map parameter profile; marsyard defaults to the mars profile'),
    ('spawn_x', '0.0', None,
     'Initial robot X position in world frame'),
    ('spawn_y', '0.0', None,
     'Initial robot Y position in world frame'),
    ('spawn_z', '0.4', None,
     'Initial robot Z position in world frame; ground is at z ~ 0 near the origin'),
    ('spawn_yaw', '0.0', None,
     'Initial robot yaw (radians) in world frame'),
]


def generate_launch_description():

    worlds_share = get_package_share_directory('leo_erc_gazebo_worlds')
    swerve_share = get_package_share_directory('swerve_gazebo')

    world_file = os.path.join(worlds_share, 'worlds', 'marsyard2020.world')
    models_path = os.path.join(worlds_share, 'models')

    declared_args = [
        DeclareLaunchArgument(
            name,
            default_value=default,
            description=description,
            **({'choices': choices} if choices else {}),
        )
        for name, default, choices, description in FORWARDED_ARGUMENTS
    ]

    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', models_path, prepend=True)

    swerve_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(swerve_share, 'launch', 'swerve_gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_file,
            **{name: LaunchConfiguration(name)
               for name, _, _, _ in FORWARDED_ARGUMENTS},
        }.items(),
    )

    return LaunchDescription([
        *declared_args,
        gz_resource_path,
        swerve_gazebo,
    ])
