cmake_minimum_required(VERSION 3.16)
project(hoverboard_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# Shared library that pluginlib loads at runtime
add_library(hoverboard_hardware SHARED
  hardware/hoverboard_system.cpp
)

target_compile_features(hoverboard_hardware PUBLIC cxx_std_17)

target_include_directories(hoverboard_hardware PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  $<INSTALL_INTERFACE:include/hoverboard_hardware>
)

ament_target_dependencies(hoverboard_hardware PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

target_compile_definitions(hoverboard_hardware PRIVATE
  "HOVERBOARD_HARDWARE_BUILDING_DLL"
)

# Register the pluginlib plugin
pluginlib_export_plugin_description_file(hardware_interface hoverboard_hardware.xml)

# Install
install(
  DIRECTORY hardware/include/
  DESTINATION include/hoverboard_hardware
)

install(TARGETS hoverboard_hardware
  EXPORT  export_hoverboard_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
endif()

ament_export_targets(export_hoverboard_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
