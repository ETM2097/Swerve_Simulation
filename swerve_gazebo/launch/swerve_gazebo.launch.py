#!/usr/bin/env python3
"""
Full Gazebo simulation of the swerve robot.
Includes: irregular terrain, 3D LiDAR, IMU, SLAM, Nav2 navigation.

Usage:
  ros2 launch swerve_gazebo swerve_gazebo.launch.py
  ros2 launch swerve_gazebo swerve_gazebo.launch.py rviz:=false
  ros2 launch swerve_gazebo swerve_gazebo.launch.py use_nav:=false   # No Nav2
  ros2 launch swerve_gazebo swerve_gazebo.launch.py slam_backend:=fastlio
  ros2 launch swerve_gazebo swerve_gazebo.launch.py rtabmap_profile:=mars    # Mars-tuned RTAB-Map
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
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
        get_package_share_directory('rtabmap_slam')
        has_rtabmap = True
    except PackageNotFoundError:
        has_rtabmap = False

    try:
        fastlio_share_path = get_package_share_directory('fast_lio')
        has_fastlio = True
    except PackageNotFoundError:
        fastlio_share_path = ''
        has_fastlio = False

    try:
        get_package_share_directory('spatio_temporal_voxel_layer')
        has_stvl = True
    except PackageNotFoundError:
        has_stvl = False

    default_nav2_params_file = os.path.join(
        pkg_share_path,
        'config',
        'nav2_params_stvl.yaml' if has_stvl else 'nav2_params.yaml'
    )

    default_world_file = os.path.join(pkg_share_path, 'worlds', 'warehouse.sdf')

    # ── Arguments ──
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        choices=['true', 'false'],
        description='Launch RViz')

    nav_arg = DeclareLaunchArgument(
        'use_nav', default_value='true',
        choices=['true', 'false'],
        description='Launch Nav2 + SLAM')

    teleop_arg = DeclareLaunchArgument(
        'use_teleop', default_value='false',
        choices=['true', 'false'],
        description='Launch teleop_twist_keyboard')

    nav2_params_arg = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=default_nav2_params_file,
        description='Path to Nav2 params file (auto-selects STVL variant when available)')

    rtabmap_viz_arg = DeclareLaunchArgument(
        'use_rtabmap_viz', default_value='false',
        choices=['true', 'false'],
        description='Launch RTAB-Map visualization node')

    slam_backend_arg = DeclareLaunchArgument(
        'slam_backend', default_value='rtabmap',
        choices=['rtabmap', 'fastlio'],
        description='SLAM backend: rtabmap (EKF+RTAB-Map) or fastlio (FAST-LIO2+RTAB-Map)')

    rtabmap_profile_arg = DeclareLaunchArgument(
        'rtabmap_profile', default_value='default',
        choices=['default', 'mars'],
        description='RTAB-Map parameter profile: default (populated/indoor) or mars (sparse rocky terrain)')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world_file,
        description='Absolute path to Gazebo world SDF file')

    spawn_x_arg = DeclareLaunchArgument(
        'spawn_x', default_value='0.0',
        description='Initial robot X position in world frame')

    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y', default_value='0.0',
        description='Initial robot Y position in world frame')

    spawn_z_arg = DeclareLaunchArgument(
        'spawn_z', default_value='0.16',
        description='Initial robot Z position in world frame')

    spawn_yaw_arg = DeclareLaunchArgument(
        'spawn_yaw', default_value='0.0',
        description='Initial robot yaw (radians) in world frame')

    # ── Paths ──
    urdf_xacro = PathJoinSubstitution([pkg_share, 'urdf', 'swerve_gazebo.urdf.xacro'])
    controllers_yaml = PathJoinSubstitution([pkg_share, 'config', 'ros2_controllers.yaml'])
    nav2_params = LaunchConfiguration('nav2_params_file')
    ekf_params = PathJoinSubstitution([pkg_share, 'config', 'ekf.yaml'])
    rtabmap_params_file = PythonExpression([
        "'rtabmap_airy_mars.yaml' if '", LaunchConfiguration('rtabmap_profile'),
        "' == 'mars' else 'rtabmap_airy.yaml'"
    ])
    rtabmap_params = PathJoinSubstitution([pkg_share, 'config', rtabmap_params_file])
    rtabmap_fastlio_params = PathJoinSubstitution([pkg_share, 'config', 'rtabmap_fastlio.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'swerve_gazebo.rviz'])
    world_file = LaunchConfiguration('world')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    stvl_backend_info = LogInfo(
        msg='STVL detected. Using nav2_params_stvl.yaml with SpatioTemporalVoxelLayer.'
        if has_stvl else
        'STVL not found. Using nav2_params.yaml. Install ros-jazzy-spatio-temporal-voxel-layer to enable it.'
    )

    # ── Robot description (xacro → URDF string) ──
    robot_description_content = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_xacro]),
        value_type=str
    )

    # ======================================================================
    # GAZEBO
    # ======================================================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([ros_gz_sim_share, 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={'gz_args': ['-r ', world_file]}.items(),
    )

    # Spawn robot entity in Gazebo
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

    # ======================================================================
    # ROBOT STATE PUBLISHER
    # ======================================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # ======================================================================
    # GAZEBO ↔ ROS2 BRIDGE
    # ======================================================================
    # Bridge Gazebo topics to ROS2:
    #   /rslidar_points/points (3D LiDAR), /imu/data, /clock, /camera (RGBD)
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/rslidar_points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen',
    )

    # ======================================================================
    # CONTROLLERS (loaded after Gazebo is running)
    # ======================================================================
    load_jsb = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
             'joint_state_broadcaster'],
        output='screen',
    )

    load_jsb_delayed = TimerAction(
        period=5.0,
        actions=[load_jsb],
    )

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

    # ======================================================================
    # Condition helpers for slam_backend selection
    # ======================================================================
    is_fastlio = PythonExpression(["'", LaunchConfiguration('slam_backend'), "' == 'fastlio'"])
    is_not_fastlio = PythonExpression(["'", LaunchConfiguration('slam_backend'), "' != 'fastlio'"])

    # ======================================================================
    # EKF (robot_localization) — disabled when using FAST-LIO2
    # ======================================================================
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params],
        condition=IfCondition(is_not_fastlio),
    )

    # ======================================================================
    # FAST-LIO2 (LiDAR-inertial odometry) — only when slam_backend:=fastlio
    # ======================================================================
    fastlio_actions = []
    if has_fastlio:
        fastlio_config = os.path.join(fastlio_share_path, 'config', 'gazebo_sim.yaml')

        fastlio_node = Node(
            package='fast_lio',
            executable='fastlio_mapping',
            name='fastlio_mapping',
            output='screen',
            parameters=[fastlio_config, {'use_sim_time': True}],
            condition=IfCondition(is_fastlio),
        )

        fastlio_info = LogInfo(
            msg='FAST-LIO2 enabled: LiDAR-inertial odometry replaces EKF.',
            condition=IfCondition(is_fastlio),
        )

        fastlio_actions.extend([fastlio_info, fastlio_node])
    else:
        fastlio_missing_warning = LogInfo(
            msg='WARNING: slam_backend=fastlio requested but fast_lio package not found! Falling back to EKF.',
            condition=IfCondition(is_fastlio),
        )
        fastlio_actions.append(fastlio_missing_warning)

    # ======================================================================
    # SLAM backend: RTAB-Map 3D (preferred) or fallback to SLAM Toolbox
    # ======================================================================
    mapping_actions = []
    if has_rtabmap:
        # Pre-sync RGB + depth into a single RGBDImage message.
        # This reduces the RTAB-Map sync group from 4 topics to 2
        # (RGBDImage + scan_cloud), fixing desync issues in Gazebo.
        # Only needed for the default (EKF) backend.
        rgbd_sync_node = Node(
            package='rtabmap_sync',
            executable='rgbd_sync',
            name='rgbd_sync',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'approx_sync': False,
                'queue_size': 30,
                'qos': 1,
            }],
            remappings=[
                ('rgb/image', '/camera/image'),
                ('rgb/camera_info', '/camera/camera_info'),
                ('depth/image', '/camera/depth_image'),
            ],
            condition=IfCondition(LaunchConfiguration('use_nav')),
        )

        # --- RTAB-Map with EKF odometry (default backend) ---
        rtabmap_3d = Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[
                rtabmap_params,
                {'use_sim_time': True}
            ],
            remappings=[
                ('scan_cloud', '/rslidar_points/points'),
                ('odom', '/odometry/filtered'),
                ('grid_map', '/map'),
            ],
            arguments=['--delete_db_on_start'],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_nav'), "' == 'true' and '",
                LaunchConfiguration('slam_backend'), "' != 'fastlio'"
            ])),
        )

        # --- RTAB-Map with FAST-LIO2 odometry ---
        rtabmap_fastlio = Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[
                rtabmap_fastlio_params,
                {'use_sim_time': True}
            ],
            remappings=[
                ('scan_cloud', '/rslidar_points/points'),
                ('odom', '/Odometry'),
                ('grid_map', '/map'),
            ],
            arguments=['--delete_db_on_start'],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_nav'), "' == 'true' and '",
                LaunchConfiguration('slam_backend'), "' == 'fastlio'"
            ])),
        )

        rtabmap_viz = Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            parameters=[
                rtabmap_params,
                {'use_sim_time': True}
            ],
            remappings=[
                ('scan_cloud', '/rslidar_points/points'),
                ('odom', '/odometry/filtered'),
                ('grid_map', '/map'),
            ],
            condition=IfCondition(LaunchConfiguration('use_rtabmap_viz')),
        )
        mapping_actions.extend([rgbd_sync_node, rtabmap_3d, rtabmap_fastlio, rtabmap_viz])
    else:
        slam_toolbox = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[nav2_params],
            condition=IfCondition(LaunchConfiguration('use_nav')),
        )

        lifecycle_manager_slam = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_slam',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 0.0,
                'node_names': ['slam_toolbox']
            }],
            condition=IfCondition(LaunchConfiguration('use_nav')),
        )

        mapping_warning = LogInfo(
            msg='rtabmap_slam not found. Falling back to slam_toolbox (2D). Install ros-jazzy-rtabmap-ros for 3D mapping.',
            condition=IfCondition(LaunchConfiguration('use_nav')),
        )

        mapping_actions.extend([mapping_warning, slam_toolbox, lifecycle_manager_slam])

    # ======================================================================
    # NAV2 STACK
    # ======================================================================
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        namespace='',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        namespace='',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        namespace='',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        namespace='',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        namespace='',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        namespace='',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 0.0,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'waypoint_follower',
                'velocity_smoother',
            ]
        }],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    # ======================================================================
    # RVIZ
    # ======================================================================
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    # ======================================================================
    # TELEOP (optional)
    # ======================================================================
    teleop = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        prefix='xterm -e',
        condition=IfCondition(LaunchConfiguration('use_teleop')),
        output='screen',
    )

    # ======================================================================
    # BUILD LAUNCH
    # ======================================================================
    return LaunchDescription([
        # Arguments
        rviz_arg,
        nav_arg,
        teleop_arg,
        nav2_params_arg,
        rtabmap_viz_arg,
        slam_backend_arg,
        rtabmap_profile_arg,
        world_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,

        # Startup info
        stvl_backend_info,

        # Gazebo + robot
        gazebo,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,

        # Controllers
        load_jsb_delayed,
        load_swerve_after_jsb,

        # Localization (EKF or FAST-LIO2, depending on slam_backend)
        ekf_node,
        *fastlio_actions,

        # SLAM + Nav2
        *mapping_actions,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager,

        # Visualization
        rviz,
        teleop,
    ])
