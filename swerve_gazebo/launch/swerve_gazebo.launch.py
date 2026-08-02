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
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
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

    default_world_file = os.path.join(pkg_share_path, 'worlds', 'irregular_terrain.sdf')

    # ── Arguments ──
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        choices=['true', 'false'],
        description='Launch RViz')

    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        choices=['true', 'false'],
        description='Run the Gazebo server only (no GUI)')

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

    localization_arg = DeclareLaunchArgument(
        'localization', default_value='false',
        description='false: SLAM, build the map (recon run). '
                    'true: localize against an existing database (mission run).')

    database_path_arg = DeclareLaunchArgument(
        'database_path',
        default_value=os.path.expanduser('~/.ros/rtabmap_marsyard.db'),
        description='RTAB-Map database: written by the recon run, read by the mission run.')

    use_icp_odometry_arg = DeclareLaunchArgument(
        'use_icp_odometry', default_value='false',
        description='Run rtabmap_odom/icp_odometry. Off by default: it is not '
                    'fused and not subscribed by anything, so it is pure load.')

    use_mola_odometry_arg = DeclareLaunchArgument(
        'use_mola_odometry', default_value='true',
        description='Run MOLA-LO lidar-inertial odometry and fuse it in the '
                    'EKF (odom1). This is the low-drift backbone of the '
                    'odometry; without it x/y/yaw are wheel+gyro dead '
                    'reckoning between loop closures.')

    use_visual_odometry_arg = DeclareLaunchArgument(
        'use_visual_odometry', default_value='false',
        description='Run rtabmap_odom/rgbd_odometry on the front ZED 2. Off '
                    'by default: it is not fused (measured 4.6 m off ground '
                    'truth) and costs a core at 1280x720.')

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
        'spawn_z', default_value='1.16',
        description='Initial robot Z position in world frame')

    spawn_yaw_arg = DeclareLaunchArgument(
        'spawn_yaw', default_value='0.0',
        description='Initial robot yaw (radians) in world frame')

    # Paths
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
        launch_arguments={'gz_args': [
            PythonExpression([
                "'-r -s ' if '", LaunchConfiguration('headless'),
                "' == 'true' else '-r '"]),
            world_file]}.items(),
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
            '/zed2_front/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/zed2_front/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/zed2_front/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/ground_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/ground_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/ground_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/zed2_rear/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/zed2_rear/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/zed2_rear/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen',
    )

    # ======================================================================
    # CONTROLLERS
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
    has_fastlio_str = 'True' if has_fastlio else 'False'
    is_fastlio = PythonExpression(
        ["'", LaunchConfiguration('slam_backend'), "' == 'fastlio' and ",
         has_fastlio_str])
    is_not_fastlio = PythonExpression(
        ["'", LaunchConfiguration('slam_backend'), "' != 'fastlio' or not ",
         has_fastlio_str])

    # ======================================================================
    # ODOMETRY: several independent sources fused by an EKF
    # ======================================================================

    lidar_sanitizer = Node(
        package='swerve_terrain',
        executable='cloud_sanitizer',
        name='lidar_sanitizer',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/rslidar_points/points',
            'output_topic': '/rslidar_points/points_clean',
            'min_range': 0.0,
            'max_range': 60.0,
            'self_filter': True,
            'self_filter_margin': 0.06,
            'preserve_organization': True,
        }],
        condition=IfCondition(is_not_fastlio),
    )

    # Lidar odometry.
    icp_odometry = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'publish_tf': False, 
            'wait_for_transform': 0.2,
            'approx_sync': False,
            'Icp/PointToPlane': 'true',
            'Icp/Iterations': '10',
            'Icp/VoxelSize': '0.2',
            'Icp/Epsilon': '0.001',
            'Icp/PointToPlaneK': '20',
            'Icp/PointToPlaneRadius': '0',
            'Icp/MaxTranslation': '3',
            'Icp/MaxCorrespondenceDistance': '2.0',
            'Icp/Strategy': '1',
            'Icp/OutlierRatio': '0.7',
            'Icp/CorrespondenceRatio': '0.01',
            'Odom/ScanKeyFrameThr': '0.4',
            'OdomF2M/ScanSubtractRadius': '0.2',
            'OdomF2M/ScanMaxSize': '15000',
            'OdomF2M/BundleAdjustment': 'false',
            'Odom/ResetCountdown': '1',
        }],
        remappings=[
            ('scan_cloud', '/rslidar_points/points_clean'),
            ('odom', '/odom_icp'),
        ],
        # OFF by default.
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_icp_odometry'), "' == 'true' and '",
            LaunchConfiguration('slam_backend'), "' != 'fastlio'"])),
    )

    # ------------------------------------------------------------------
    # MOLA-LO
    # ------------------------------------------------------------------
    use_mola = PythonExpression([
        "'", LaunchConfiguration('use_mola_odometry'), "' == 'true' and '",
        LaunchConfiguration('slam_backend'), "' != 'fastlio'"])

    dense_sanitizer = Node(
        package='swerve_terrain',
        executable='cloud_sanitizer',
        name='lidar_sanitizer_dense',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/rslidar_points/points',
            'output_topic': '/rslidar_points/points_dense',
            'min_range': 0.0,
            'max_range': 60.0,
            'self_filter': True,
            'self_filter_margin': 0.06,
            'preserve_organization': False,
        }],
        condition=IfCondition(use_mola),
    )

    mola_share_path = None
    try:
        mola_share_path = get_package_share_directory('mola_lidar_odometry')
    except PackageNotFoundError:
        pass

    mola_actions = []
    if mola_share_path:
        mola_odometry = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mola_share_path, 'ros2-launchs',
                             'ros2-lidar-odometry.launch.py')),
            launch_arguments={
                'use_sim_time': 'True',
                'lidar_topic_name': '/rslidar_points/points_dense',
                'lidar_topic_type': 'PointCloud2',
                'lidar_qos_reliability': 'best_effort',
                'imu_topic_name': '/imu/data',
                'imu_qos_reliability': 'best_effort',
                'mola_lo_reference_frame': 'odom',
                'mola_tf_base_link': 'base_footprint',
                'publish_localization_following_rep105': 'False',
                'use_state_estimator': 'False',
                'forward_ros_tf_odom_to_mola': 'False',
                'ignore_lidar_pose_from_tf': 'false',
                'ignore_imu_pose_from_tf': 'false',
                'use_rviz': 'False',
                'use_mola_gui': 'False',
                'use_diagnostic_aggregator': 'False',
                'generate_simplemap': 'False',
            }.items(),
            condition=IfCondition(use_mola),
        )
        mola_actions = [
            SetEnvironmentVariable('MOLA_LOCALIZATION_PUBLISH_TF', 'false'),
            SetEnvironmentVariable('MOLA_TF_FOOTPRINT_LINK', ''),
            dense_sanitizer,
            mola_odometry,
        ]
    else:
        mola_actions = [LogInfo(
            msg='mola_lidar_odometry not found: the EKF runs on wheels+IMU '
                'only and WILL drift. Install ros-jazzy-mola-lidar-odometry.',
            condition=IfCondition(use_mola)),
        ]

    # Visual odometry from the front ZED 2.
    visual_odometry = Node(
        package='rtabmap_odom',
        executable='rgbd_odometry',
        name='visual_odometry',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'publish_tf': False,
            'wait_for_transform': 0.2,
            'approx_sync': True,
            'approx_sync_max_interval': 0.05,
            'wait_imu_to_init': False,
            'publish_null_when_lost': False,
            'Odom/Strategy': '0',
            'Odom/ResetCountdown': '1',
            'Vis/MinInliers': '10',
        }],
        remappings=[
            ('rgb/image', '/zed2_front/image'),
            ('rgb/camera_info', '/zed2_front/camera_info'),
            ('depth/image', '/zed2_front/depth_image'),
            ('odom', '/odom_visual'),
        ],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_visual_odometry'), "' == 'true' and '",
            LaunchConfiguration('slam_backend'), "' != 'fastlio'"])),
    )

    # Constraints the rover satisfies by construction: body-frame vz = 0 while
    # driving, and a full zero-velocity update when the wheels are stopped.
    motion_constraints = Node(
        package='swerve_terrain',
        executable='motion_constraints',
        name='motion_constraints',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': '/odom',
            'output_topic': '/motion_constraints',
            'body_frame': 'base_footprint',
            'vz_stddev': 0.05,
            'zupt_stddev': 0.005,
        }],
        condition=IfCondition(is_not_fastlio),
    )

    # Robot-centric elevation map: as ANYBotics
    elevation_mapping = Node(
        package='swerve_terrain',
        executable='elevation_mapping',
        name='elevation_mapping',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('swerve_terrain'), 'config', 'elevation_mapping.yaml'])],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    # Traversability: deriva slope/step/roughness/cost del mapa de elevacion y
    # publica el costmap (0..100) para Nav2.
    traversability = Node(
        package='swerve_terrain',
        executable='traversability',
        name='traversability',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('swerve_terrain'), 'config', 'traversability.yaml'])],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    # Segunda instancia del mismo nodo sobre el mapa de elevacion global. 
    # Sin ella el costmap global de Nav2 no tiene terreno
    # mas alla de los 12 m
    traversability_global = Node(
        package='swerve_terrain',
        executable='traversability',
        name='traversability_global',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('swerve_terrain'), 'config', 'traversability_global.yaml'])],
        remappings=[
            ('elevation_map', 'elevation_map_global'),
            ('traversability_map', 'traversability_map_global'),
            ('/traversability_costmap', '/traversability_costmap_global'),
            ('/terrain_hazards', '/terrain_hazards_global'),
        ],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params],
        condition=IfCondition(is_not_fastlio),
    )

    # NOT USED JUST FOR TESTING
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
        # rgbd_sync removed. It fed /rgbd_image, which nothing subscribed to:
        # all three rtabmap configs set subscribe_rgb/depth/rgbd to false, so
        # RTAB-Map is lidar-only here. Its inputs (/camera/*) are gone anyway,
        # replaced by the two ZED 2.

        # --- RTAB-Map with EKF odometry (default backend) ---
        rtabmap_3d = Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[
                rtabmap_params,
                {
                    'use_sim_time': True,
                    'database_path': LaunchConfiguration('database_path'),
                    'Mem/IncrementalMemory': ParameterValue(PythonExpression([
                        "'false' if '", LaunchConfiguration('localization'),
                        "' == 'true' else 'true'"]), value_type=str),
                    'Mem/InitWMWithAllNodes': ParameterValue(PythonExpression([
                        "'true' if '", LaunchConfiguration('localization'),
                        "' == 'true' else 'false'"]), value_type=str),
                    'RGBD/StartAtOrigin': ParameterValue('false', value_type=str),
                }
            ],
            remappings=[
                ('scan_cloud', '/rslidar_points/points_clean'),
                ('rgb/image', '/zed2_front/image'),
                ('rgb/camera_info', '/zed2_front/camera_info'),
                ('depth/image', '/zed2_front/depth_image'),
                ('imu', '/imu/data'),
                ('grid_map', '/map'),
            ],
            arguments=[PythonExpression([
                "'' if '", LaunchConfiguration('localization'),
                "' == 'true' else '--delete_db_on_start'"])],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_nav'), "' == 'true' and '",
                LaunchConfiguration('slam_backend'), "' != 'fastlio'"
            ])),
        )

        # NOT USED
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
                ('scan_cloud', '/rslidar_points/points_clean'),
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
                ('scan_cloud', '/rslidar_points/points_clean'),
                ('rgb/image', '/zed2_front/image'),
                ('rgb/camera_info', '/zed2_front/camera_info'),
                ('grid_map', '/map'),
            ],
            condition=IfCondition(LaunchConfiguration('use_rtabmap_viz')),
        )
        mapping_actions.extend([rtabmap_3d, rtabmap_fastlio, rtabmap_viz])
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
        remappings=[('cmd_vel', '/cmd_vel_nav')],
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
        remappings=[
            ('cmd_vel', '/cmd_vel_nav'),
            ('cmd_vel_smoothed', '/cmd_vel'),
        ],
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
        headless_arg,
        nav_arg,
        teleop_arg,
        nav2_params_arg,
        rtabmap_viz_arg,
        localization_arg,
        database_path_arg,
        use_icp_odometry_arg,
        use_mola_odometry_arg,
        use_visual_odometry_arg,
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

        # Localization
        lidar_sanitizer,
        *mola_actions,
        icp_odometry,
        visual_odometry,
        motion_constraints,
        ekf_node,
        elevation_mapping,
        traversability,
        traversability_global,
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
