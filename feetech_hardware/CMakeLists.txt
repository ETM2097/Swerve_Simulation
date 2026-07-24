cmake_minimum_required(VERSION 3.16)
project(feetech_hardware LANGUAGES CXX)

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

add_library(feetech_hardware SHARED
  hardware/feetech_system.cpp
)

target_compile_features(feetech_hardware PUBLIC cxx_std_17)

target_include_directories(feetech_hardware PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  $<INSTALL_INTERFACE:include/feetech_hardware>
)

ament_target_dependencies(feetech_hardware PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

target_compile_definitions(feetech_hardware PRIVATE
  "FEETECH_HARDWARE_BUILDING_DLL"
)

pluginlib_export_plugin_description_file(hardware_interface feetech_hardware.xml)

install(
  DIRECTORY hardware/include/
  DESTINATION include/feetech_hardware
)

install(TARGETS feetech_hardware
  EXPORT  export_feetech_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
endif()

ament_export_targets(export_feetech_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
