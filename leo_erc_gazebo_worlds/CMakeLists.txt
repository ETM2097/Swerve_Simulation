cmake_minimum_required(VERSION 3.8)
project(leo_erc_gazebo_worlds)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

# ---------------------------------------------------------------------------
# Generate the .world (SDF) files from their .world.xacro sources.
# Every world includes the fragments under worlds/sdf/, so all of them are
# dependencies of every generated file.
# ---------------------------------------------------------------------------
file(GLOB world_xacro_fragments ${CMAKE_CURRENT_SOURCE_DIR}/worlds/sdf/*.xacro)

file(GLOB world_xacro_files ${CMAKE_CURRENT_SOURCE_DIR}/worlds/*.world.xacro)

set(generated_worlds "")
foreach(xacro_file ${world_xacro_files})
  get_filename_component(xacro_name ${xacro_file} NAME)
  string(REGEX REPLACE "\\.xacro$" "" world_name ${xacro_name})
  set(world_out ${CMAKE_CURRENT_BINARY_DIR}/worlds/${world_name})

  add_custom_command(
    OUTPUT ${world_out}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/worlds
    COMMAND xacro ${xacro_file} -o ${world_out}
    DEPENDS ${xacro_file} ${world_xacro_fragments}
    COMMENT "Generating ${world_name}"
    VERBATIM
  )

  list(APPEND generated_worlds ${world_out})
endforeach()

add_custom_target(generate_world_files ALL DEPENDS ${generated_worlds})

install(FILES ${generated_worlds}
  DESTINATION share/${PROJECT_NAME}/worlds
)

# ---------------------------------------------------------------------------
# Resources. models/ must be on GZ_SIM_RESOURCE_PATH for model:// to resolve.
# ---------------------------------------------------------------------------
install(DIRECTORY models media
  DESTINATION share/${PROJECT_NAME}
)

# Gazebo Sim cannot read the Ogre material scripts under media/, so the landmark
# board textures are also exposed as a resource directory that model:// URIs can
# reach: model://erc_landmark/materials/textures/erc_landmark_<id>.png
install(DIRECTORY media/materials/textures/
  DESTINATION share/${PROJECT_NAME}/models/erc_landmark/materials/textures
  FILES_MATCHING PATTERN "erc_landmark_*.png"
)

ament_package()
