cmake_minimum_required(VERSION 3.8)
project(swerve_terrain)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(urdf REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(message_filters REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 REQUIRED)

# ---------------------------------------------------------------------------
# cloud_sanitizer: strips non-finite points so downstream consumers that assume
# a dense cloud (MOLA-LO, the elevation mapper) behave.
# ---------------------------------------------------------------------------
add_executable(cloud_sanitizer src/cloud_sanitizer_node.cpp)
ament_target_dependencies(cloud_sanitizer
  rclcpp sensor_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs urdf)

# ---------------------------------------------------------------------------
# motion_constraints: the constraints a wheeled rover satisfies by construction
# (body-frame vz = 0, plus ZUPT when stopped), for the EKF to fuse.
# ---------------------------------------------------------------------------
add_executable(motion_constraints src/motion_constraints_node.cpp)
ament_target_dependencies(motion_constraints rclcpp geometry_msgs nav_msgs sensor_msgs)

# ---------------------------------------------------------------------------
# elevation_mapping: robot-centric elevation map with per-cell height variance.
# ---------------------------------------------------------------------------
add_executable(elevation_mapping src/elevation_mapping_node.cpp)
ament_target_dependencies(elevation_mapping
  rclcpp sensor_msgs std_srvs tf2 tf2_ros tf2_eigen
  grid_map_core grid_map_ros grid_map_msgs)
target_link_libraries(elevation_mapping Eigen3::Eigen)

# ---------------------------------------------------------------------------
# traversability_core: nucleo puro (sin ROS) que deriva las capas slope /
# step / roughness / cost de la capa de elevacion. Unit-testeable con gtest.
# ---------------------------------------------------------------------------
add_library(traversability_core src/traversability.cpp)
target_include_directories(traversability_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(traversability_core grid_map_core)

# ---------------------------------------------------------------------------
# grid_paint: nucleo puro (sin rclcpp) del pintado OccupancyGrid -> Costmap2D
# que el plugin de capa de Nav2 delega. Unit-testeable con gtest.
# ---------------------------------------------------------------------------
add_library(grid_paint src/grid_paint.cpp)
target_include_directories(grid_paint PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(grid_paint nav2_costmap_2d nav_msgs)
# La estatica se enlaza dentro del plugin .so: sin -fPIC el linker la rechaza.
set_target_properties(grid_paint PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# traversability_layer: plugin pluginlib de capa de Nav2 (envoltorio ROS de
# grid_paint). Suscribe /traversability_costmap y lo pinta en el costmap.
# ---------------------------------------------------------------------------
add_library(traversability_layer SHARED src/traversability_layer.cpp)
target_include_directories(traversability_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(traversability_layer
  rclcpp nav2_costmap_2d pluginlib tf2 tf2_ros tf2_geometry_msgs nav_msgs)
target_link_libraries(traversability_layer grid_paint)

# ---------------------------------------------------------------------------
# traversability: envoltorio ROS de traversability_core. GridMap de elevacion
# -> capas de traversabilidad + OccupancyGrid para Nav2 + nube de hazards.
# ---------------------------------------------------------------------------
add_executable(traversability src/traversability_node.cpp)
ament_target_dependencies(traversability rclcpp grid_map_ros nav_msgs sensor_msgs)
target_link_libraries(traversability traversability_core)

install(TARGETS
  cloud_sanitizer
  motion_constraints
  elevation_mapping
  traversability
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS traversability_core grid_paint traversability_layer DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

pluginlib_export_plugin_description_file(nav2_costmap_2d traversability_layer_plugin.xml)
ament_export_libraries(traversability_layer)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  # yaml-cpp: los tests de perfil LEEN los YAML que se despliegan en vez de
  # repetir sus numeros, para que editar mal el YAML rompa el test.
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_traversability test/test_traversability.cpp)
  target_link_libraries(test_traversability traversability_core yaml-cpp::yaml-cpp)
  target_compile_definitions(test_traversability PRIVATE
    SWERVE_TERRAIN_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")

  ament_add_gtest(test_grid_paint test/test_grid_paint.cpp)
  target_link_libraries(test_grid_paint grid_paint)
endif()

ament_package()
