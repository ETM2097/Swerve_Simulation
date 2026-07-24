#!/usr/bin/env python3
"""
Minimal launch: Gazebo + swerve robot + joystick teleop node only.
No RViz, no Nav2, no SLAM, no EKF.

Usage:
  ros2 launch swerve_gazebo simple_mover.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory


def generate_launch_description():

    pkg_share = FindPackageShare('swerve_gazebo')
    ros_gz_sim_share = FindPackageShare('ros_gz_sim')
    pkg_share_path = get_package_share_directory('swerve_gazebo')

    try:
        leo_worlds_share_path = get_package_share_directory('leo_gz_worlds')
    except PackageNotFoundError:
        leo_worlds_share_path = '/home/enric_talens/Documents/TESTT/src/leo_simulator-ros2/leo_gz_worlds'

    default_world_file = os.path.join(pkg_share_path, 'worlds', 'warehouse.sdf')
    leo_models_path = os.path.join(leo_worlds_share_path, 'models')

    try:
        tars_scripts_path = os.path.join(
            get_package_share_directory('tars_robot'), 'scripts'
        )
    except PackageNotFoundError:
        tars_scripts_path = '/home/enric_talens/Documents/TESTT/src/tars_robot/scripts'
    teleop_script = os.path.join(tars_scripts_path, 'xpadneo_to_swerve_teleop.py')

    # ── Arguments ──
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world_file,
        description='Absolute path to Gazebo world SDF file')

    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value='0.0')
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value='0.0')
    spawn_z_arg = DeclareLaunchArgument('spawn_z', default_value='0.16')
    spawn_yaw_arg = DeclareLaunchArgument('spawn_yaw', default_value='0.0')

    max_linear_arg = DeclareLaunchArgument(
        'max_linear_speed', default_value='3.0',
        description='Joystick max linear speed (m/s)')
    max_lateral_arg = DeclareLaunchArgument(
        'max_lateral_speed', default_value='2.0',
        description='Joystick max lateral (strafe) speed (m/s)')
    max_angular_arg = DeclareLaunchArgument(
        'max_angular_speed', default_value='5.0',
        description='Joystick max angular speed (rad/s)')

    # ── Paths ──
    urdf_xacro = PathJoinSubstitution([pkg_share, 'urdf', 'swerve_gazebo.urdf.xacro'])
    world_file = LaunchConfiguration('world')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            leo_models_path,
            ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')
        ]
    )

    robot_description_content = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_xacro]),
        value_type=str
    )

    # ── Gazebo ──
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([ros_gz_sim_share, 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={'gz_args': ['-r ', world_file]}.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'tars_swerve',
            '-topic', '/robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw,
        ],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # Minimal bridge: only /clock so use_sim_time works.
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    # ── Controllers ──
    load_jsb = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
             'joint_state_broadcaster'],
        output='screen',
    )
    load_jsb_delayed = TimerAction(period=5.0, actions=[load_jsb])

    load_swerve = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
             'swerve_drive_controller'],
        output='screen',
    )
    load_swerve_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_jsb,
            on_exit=[load_swerve],
        )
    )

    # ── Xbox teleop node ──
    # Run the script with the system python interpreter once the swerve
    # controller is active. This avoids needing to register the script as a
    # ROS2 executable in setup.py.
    teleop = TimerAction(
        period=8.0,
        actions=[
            ExecuteProcess(
                cmd=['python3', teleop_script,
                     '--ros-args',
                     '-p', ['max_linear_speed:=', LaunchConfiguration('max_linear_speed')],
                     '-p', ['max_lateral_speed:=', LaunchConfiguration('max_lateral_speed')],
                     '-p', ['max_angular_speed:=', LaunchConfiguration('max_angular_speed')],
                     '-p', 'cmd_topic:=/cmd_vel'],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        world_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        max_linear_arg,
        max_lateral_arg,
        max_angular_arg,

        gz_resource_path,

        gazebo,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,

        load_jsb_delayed,
        load_swerve_after_jsb,

        teleop,
    ])
