cmake_minimum_required(VERSION 3.31)
project(tobas_tools)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    tf2_ros
    tobas_kdl_conversions
    tobas_path_tools
    tobas_ros2_tools
    tobas_drone_core
    tobas_constants
    tobas_msgs_adapter
    tobas_command_msgs_adapter
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME}
  SOURCE_GLOBS src/*.cpp
  LINK_LIBRARIES
    tf2_ros::tf2_ros
    tobas_kdl_conversions::tobas_kdl_conversions
    tobas_path_tools::tobas_path_tools
    tobas_ros2_tools::tobas_ros2_tools
    tobas_drone_core::tobas_drone_core
    tobas_constants::tobas_constants
    tobas_msgs_adapter::tobas_msgs_adapter
    tobas_command_msgs_adapter::tobas_command_msgs_adapter
)

tobas_add_executables(TARGETS_TO_INSTALL SOURCE_GLOBS examples/*.cpp LINK_LIBRARIES ${PROJECT_NAME})

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include
)
install(DIRECTORY include/${PROJECT_NAME} DESTINATION include)
install(TARGETS ${TARGETS_TO_INSTALL} DESTINATION lib/${PROJECT_NAME})

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
