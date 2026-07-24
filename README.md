# Swerve_Simulation

Simulación en ROS 2 de un rover con tracción **swerve** (4 ruedas con dirección
independiente) para el **European Rover Challenge (ERC)**. Incluye simulación en
Gazebo sobre terreno irregular, LiDAR 3D + IMU + cámara RGBD, mapeado SLAM,
localización con EKF y navegación autónoma con Nav2. También contiene las
interfaces de hardware para desplegar el mismo stack sobre el rover real.

## Paquetes

| Paquete | Descripción |
|---------|-------------|
| [`swerve_gazebo`](swerve_gazebo/) | Simulación completa en Gazebo: mundo, sensores, SLAM (RTAB-Map / SLAM Toolbox / FAST-LIO2), EKF y Nav2. |
| [`mobile_description`](mobile_description/) | Descripción del robot (URDF/xacro) y mallas 3D del chasis, ruedas y sensores. |
| [`ffw_swerve_drive_controller`](ffw_swerve_drive_controller/) | Controlador `ros2_control` de tracción swerve (cinemática inversa + odometría). |
| [`feetech_hardware`](feetech_hardware/) | Interfaz `ros2_control` para los servos de dirección Feetech STS (hardware real). |
| [`hoverboard_hardware`](hoverboard_hardware/) | Interfaz `ros2_control` para los motores de tracción sobre controladoras hoverboard (hardware real). |

## Requisitos

- ROS 2 Jazzy
- Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`)
- Nav2, `robot_localization`, `slam_toolbox` y/o `rtabmap_ros`

## Compilación

Clona el repositorio dentro del `src/` de tu workspace de ROS 2 y compila:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Uso

Lanzar la simulación completa (Gazebo + SLAM + Nav2 + RViz):

```bash
ros2 launch swerve_gazebo swerve_gazebo.launch.py
```

Opciones útiles:

```bash
# Sin Nav2 ni SLAM (solo simulación)
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_nav:=false

# Sin RViz
ros2 launch swerve_gazebo swerve_gazebo.launch.py rviz:=false

# Cambiar el backend de SLAM
ros2 launch swerve_gazebo swerve_gazebo.launch.py slam_backend:=fastlio

# Perfil de RTAB-Map ajustado a terreno marciano
ros2 launch swerve_gazebo swerve_gazebo.launch.py rtabmap_profile:=mars

# Teleoperación por teclado
ros2 launch swerve_gazebo swerve_gazebo.launch.py use_teleop:=true
```

Lanzamiento mínimo (Gazebo + robot + teleop, sin SLAM ni Nav2):

```bash
ros2 launch swerve_gazebo simple_mover.launch.py
```

## Licencia

El proyecto se distribuye bajo **Apache-2.0** (ver [`LICENSE`](LICENSE)). Cada
paquete conserva su propia licencia:

| Paquete | Licencia | Copyright / atribución |
|---------|----------|------------------------|
| [`swerve_gazebo`](swerve_gazebo/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
| [`mobile_description`](mobile_description/LICENSE) | BSD-3-Clause | © 2026 rubend (`rdargurr@upv.edu.es`) |
| [`ffw_swerve_drive_controller`](ffw_swerve_drive_controller/LICENSE) | Apache-2.0 | © 2025 ROBOTIS Co., Ltd. — autor original Geonhee Lee (`lgh@robotis.com`), ver [`NOTICE`](ffw_swerve_drive_controller/NOTICE) |
| [`feetech_hardware`](feetech_hardware/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
| [`hoverboard_hardware`](hoverboard_hardware/LICENSE) | Apache-2.0 | ETM2097 (`etalmir@upv.edu.es`) |
