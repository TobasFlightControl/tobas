cmake_minimum_required(VERSION 3.31)
project(tobas_rviz_plugin)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tf2_eigen rviz_common rviz_default_plugins tobas_ros2_tools tobas_visualization_msgs)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_definitions(-DQT_NO_KEYWORDS)
set(CMAKE_AUTOMOC ON)

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME}_lib SOURCE_GLOBS src/*.cpp include/*.hpp
  LINK_LIBRARIES tf2_eigen::tf2_eigen rviz_common::rviz_common rviz_default_plugins::rviz_default_plugins
                 tobas_ros2_tools::tobas_ros2_tools tobas_visualization_msgs::tobas_visualization_msgs
)

tobas_add_shared_library(${PROJECT_NAME} SOURCE_GLOBS plugins/*.cpp LINK_LIBRARIES ${PROJECT_NAME}_lib)

install(
  TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(rviz_common rviz_plugin_description.xml)

# Include license texts and third-party notices to satisfy redistribution requirements.
install(FILES ../../../LICENSE ../../../THIRD_PARTY_NOTICES.txt DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ../../../LICENSES DESTINATION share/${PROJECT_NAME})

ament_package()
