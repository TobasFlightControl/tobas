cmake_minimum_required(VERSION 3.31)
project(tobas_dparam_client)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_path_tools tobas_ros2_tools tobas_dparam_common tobas_dparam_msgs)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME} SOURCE_GLOBS src/*.cpp
  LINK_LIBRARIES tobas_path_tools::tobas_path_tools tobas_ros2_tools::tobas_ros2_tools
                 tobas_dparam_common::tobas_dparam_common tobas_dparam_msgs::tobas_dparam_msgs
)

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

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
