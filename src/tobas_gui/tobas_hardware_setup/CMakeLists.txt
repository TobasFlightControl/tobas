cmake_minimum_required(VERSION 3.31)
project(tobas_hardware_setup)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    ament_index_cpp
    geometry_msgs
    magic_enum
    sensor_msgs
    std_srvs
    visualization_msgs
    tobas_dparam_client
    tobas_dsp
    tobas_eigen_conversions
    tobas_kdl
    tobas_kdl_conversions
    tobas_time_tools
    tobas_geographic
    tobas_drone_core
    tobas_real_common
    tobas_real_msgs
    tobas_qt_tools
    tobas_qwt_vendor
    tobas_rqt_tools
    tobas_rqt_bridge
    tobas_rviz_wrapper
    tobas_gui_common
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
    ament_index_cpp::ament_index_cpp
    geometry_msgs::geometry_msgs
    magic_enum::magic_enum
    sensor_msgs::sensor_msgs
    std_srvs::std_srvs
    visualization_msgs::visualization_msgs
    tobas_dparam_client::tobas_dparam_client
    tobas_dsp::tobas_dsp
    tobas_eigen_conversions::tobas_eigen_conversions
    tobas_kdl::tobas_kdl
    tobas_kdl_conversions::tobas_kdl_conversions
    tobas_time_tools::tobas_time_tools
    tobas_geographic::tobas_geographic
    tobas_drone_core::tobas_drone_core
    tobas_real_common::tobas_real_common
    tobas_real_msgs::tobas_real_msgs
    tobas_qt_tools::tobas_qt_tools
    tobas_qwt_vendor::qwt
    tobas_rqt_tools::tobas_rqt_tools
    tobas_rqt_bridge::tobas_rqt_bridge
    tobas_rviz_wrapper::tobas_rviz_wrapper
    tobas_gui_common::tobas_gui_common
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
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
