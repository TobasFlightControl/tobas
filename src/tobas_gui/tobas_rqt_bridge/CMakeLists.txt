cmake_minimum_required(VERSION 3.31)
project(tobas_rqt_bridge)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    Qt6Core
    tobas_path_tools
    tobas_ros2_tools
    tobas_constants
    tobas_real_common
    tobas_real_msgs
    tobas_msgs_adapter
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_definitions(-DQT_NO_KEYWORDS)
set(CMAKE_AUTOMOC ON)

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME}
  SOURCE_GLOBS src/*.cpp include/*.hpp
  LINK_LIBRARIES
    Qt6::Core
    tobas_path_tools::tobas_path_tools
    tobas_ros2_tools::tobas_ros2_tools
    tobas_constants::tobas_constants
    tobas_real_common::tobas_real_common
    tobas_real_msgs::tobas_real_msgs
    tobas_msgs_adapter::tobas_msgs_adapter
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
