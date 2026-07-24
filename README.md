# Swerve_Simulation

ROS 2 simulation of a rover with **swerve** drive (4 independently steered
wheels) for the **European Rover Challenge (ERC)**. It includes simulation in
Gazebo over rough terrain, 3D LiDAR + IMU + RGBD camera, SLAM mapping,
localization with EKF and autonomous navigation with Nav2. It also contains the
hardware interfaces to deploy the same stack on the real rover.

## Packages

| Package | Description |
|---------|-------------|
| [`swerve_gazebo`](swerve_gazebo/) | Full Gazebo simulation: world, sensors, SLAM (RTAB-Map / SLAM Toolbox / FAST-LIO2), EKF and Nav2. |
| [`mobile_description`](mobile_description/) | Robot description (URDF/xacro) and 3D meshes of the chassis, wheels and sensors. |
| [`ffw_swerve_drive_controller`](ffw_swerve_drive_controller/) | `ros2_control` swerve drive controller (inverse kinematics + odometry). |
| [`feetech_hardware`](feetech_hardware/) | `ros2_control` interface for the Feetech STS steering servos (real hardware). |
| [`hoverboard_hardware`](hoverboard_hardware/) | `ros2_control` interface for the drive motors on hoverboard controllers (real hardware). |

## Requirements

- ROS 2 Jazzy
- Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`)
- Nav2, `robot_localization`, `slam_toolbox` and/or `rtabmap_ros`

## Build

Clone the repository into the `src/` folder of your ROS 2 workspace and build:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Usage

Launch the full simulation (Gazebo + SLAM + Nav2 + RViz):

```bash
ros2 launch swerve_gazebo swerve_gazebo.launch.py
```

Useful options:

```bash
# Without Nav2 or SLAM (simulation only)
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_nav:=false

# Without RViz
ros2 launch swerve_gazebo swerve_gazebo.launch.py rviz:=false

# Change the SLAM backend
ros2 launch swerve_gazebo swerve_gazebo.launch.py slam_backend:=fastlio

# RTAB-Map profile tuned for Martian terrain
ros2 launch swerve_gazebo swerve_gazebo.launch.py rtabmap_profile:=mars

# Keyboard teleoperation
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_teleop:=true
```

Minimal launch (Gazebo + robot + teleop, no SLAM or Nav2):

```bash
ros2 launch swerve_gazebo simple_mover.launch.py
```

## License

The project is distributed under **Apache-2.0** (see [`LICENSE`](LICENSE)). Each
package keeps its own license:

| Package | License | Copyright / attribution |
|---------|---------|-------------------------|
| [`swerve_gazebo`](swerve_gazebo/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
| [`mobile_description`](mobile_description/LICENSE) | BSD-3-Clause | © 2026 rubend (`rdargurr@upv.edu.es`) |
| [`ffw_swerve_drive_controller`](ffw_swerve_drive_controller/LICENSE) | Apache-2.0 | © 2025 ROBOTIS Co., Ltd. — original author Geonhee Lee (`lgh@robotis.com`), see [`NOTICE`](ffw_swerve_drive_controller/NOTICE) |
| [`feetech_hardware`](feetech_hardware/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
| [`hoverboard_hardware`](hoverboard_hardware/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
