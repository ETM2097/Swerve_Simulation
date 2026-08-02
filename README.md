# Swerve_Simulation

ROS 2 simulation of a rover with **swerve** drive (4 independently steered
wheels) for the **European Rover Challenge (ERC)**. It includes simulation in
Gazebo over rough terrain and over the ERC marsyard terrains, 3D LiDAR + IMU +
RGBD camera, SLAM mapping, localization with EKF fused with lidar-inertial
odometry, elevation mapping with traversability estimation and autonomous
navigation with Nav2. It also contains the hardware interfaces to deploy the
same stack on the real rover.

## Demo

[![Swerve rover simulation](https://img.youtube.com/vi/poUEzoNu3Vw/maxresdefault.jpg)](https://youtu.be/poUEzoNu3Vw)

## Packages

| Package | Description |
|---------|-------------|
| [`swerve_gazebo`](swerve_gazebo/) | Full Gazebo simulation: world, sensors, SLAM (RTAB-Map / SLAM Toolbox / FAST-LIO2), MOLA-LO lidar-inertial odometry, EKF and Nav2. |
| [`swerve_terrain`](swerve_terrain/) | Robot-centric elevation mapping, traversability estimation (slope / step / roughness) and the Nav2 costmap layer that consumes it. |
| [`mobile_description`](mobile_description/) | Robot description (URDF/xacro) and 3D meshes of the chassis, wheels and sensors. |
| [`ffw_swerve_drive_controller`](ffw_swerve_drive_controller/) | `ros2_control` swerve drive controller (inverse kinematics + odometry). |
| [`leo_erc_gazebo_worlds`](leo_erc_gazebo_worlds/) | ERC marsyard 2020 / 2021 / 2022 terrains, ported from Leo Rover to Gazebo Sim. |
| [`feetech_hardware`](feetech_hardware/) | `ros2_control` interface for the Feetech STS steering servos (real hardware). |
| [`hoverboard_hardware`](hoverboard_hardware/) | `ros2_control` interface for the drive motors on hoverboard controllers (real hardware). |

## Requirements

- ROS 2 Jazzy
- Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`)
- Nav2, `robot_localization`, `slam_toolbox` and/or `rtabmap_ros`
- `grid_map` (elevation and traversability maps)
- `mola_lidar_odometry` (lidar-inertial odometry; optional, but enabled by
  default — without it the EKF runs on wheels + IMU only and drifts)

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

On the ERC marsyard 2020 terrain (same stack, with the `mars` RTAB-Map profile
by default):

```bash
ros2 launch swerve_gazebo marsyard2020.launch.py

# Spawn somewhere else on the terrain
ros2 launch swerve_gazebo marsyard2020.launch.py spawn_x:=12.0 spawn_y:=-5.0

# World + sensors + keyboard teleoperation.
ros2 launch swerve_gazebo marsyard2020.launch.py use_teleop:=true
```

Useful options (`marsyard2020.launch.py` forwards them to
`swerve_gazebo.launch.py`, so they work on either):

```bash
# Without Nav2 or SLAM (simulation only)
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_nav:=false

# Without RViz
ros2 launch swerve_gazebo swerve_gazebo.launch.py rviz:=false

# Without the Gazebo GUI (server only)
ros2 launch swerve_gazebo swerve_gazebo.launch.py headless:=true

# Change the SLAM backend
ros2 launch swerve_gazebo swerve_gazebo.launch.py slam_backend:=fastlio

# RTAB-Map profile tuned for Martian terrain
ros2 launch swerve_gazebo swerve_gazebo.launch.py rtabmap_profile:=mars

# Without MOLA-LO: the EKF falls back to wheels + IMU and drifts
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_mola_odometry:=false

# Mission run: localize against the database built by a previous mapping run
ros2 launch swerve_gazebo marsyard2020.launch.py \
    localization:=true database_path:=~/.ros/rtabmap_marsyard.db

# Keyboard teleoperation (teleop_twist_keyboard in its own xterm window)
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_teleop:=true
```

Minimal launch (Gazebo + robot + Xbox joystick teleop, no SLAM or Nav2):

```bash
ros2 launch swerve_gazebo simple_mover.launch.py
```

Elevation mapping on its own, against an already running stack:

```bash
ros2 launch swerve_terrain terrain_mapping.launch.py
```

## License

The project is distributed under **Apache-2.0** (see [`LICENSE`](LICENSE)). Each
package keeps its own license:

| Package | License | Copyright / attribution |
|---------|---------|-------------------------|
| [`swerve_gazebo`](swerve_gazebo/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
| [`swerve_terrain`](swerve_terrain/LICENSE) | Apache-2.0 | © 2026 ETM2097 (`etalmir@upv.edu.es`) |
| [`mobile_description`](mobile_description/LICENSE) | BSD-3-Clause | © 2026 rubend (`rdargurr@upv.edu.es`) |
| [`ffw_swerve_drive_controller`](ffw_swerve_drive_controller/LICENSE) | Apache-2.0 | © 2025 ROBOTIS Co., Ltd. — original author Geonhee Lee (`lgh@robotis.com`), see [`NOTICE`](ffw_swerve_drive_controller/NOTICE) |
| [`leo_erc_gazebo_worlds`](leo_erc_gazebo_worlds/LICENSE) | MIT | © 2021 Kell Ideas Ltd. — original author Błażej Sowa (`blazej@fictionlab.pl`), ported to ROS 2 / Gazebo Sim, see [`NOTICE`](leo_erc_gazebo_worlds/NOTICE) |
| [`feetech_hardware`](feetech_hardware/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
| [`hoverboard_hardware`](hoverboard_hardware/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |

One file does not follow the license of its package:
[`swerve_gazebo/config/mola_edges.yaml`](swerve_gazebo/config/mola_edges.yaml)
is a modified copy of a configuration file shipped with `mola_lidar_odometry`
and stays under **GPL-3.0**. It is parameter data read at runtime by the
separate MOLA process; no MOLA source is compiled into or linked with this
repository.

`swerve_terrain` implements the elevation mapping method of Fankhauser, Bloesch
and Hutter, *"Probabilistic Terrain Mapping for Mobile Robots with Uncertain
Localization"* (IEEE RA-L 3(4), 2018). It is an independent implementation of
the published method, not a port of ANYbotics' `elevation_mapping` package.
