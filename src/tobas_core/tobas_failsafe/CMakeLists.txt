cmake_minimum_required(VERSION 3.31)
project(tobas_failsafe)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    tobas_dsp
    tobas_node
    tobas_tools
    tobas_msgs_adapter
    tobas_drone_msgs_adapter
    tobas_mission_items
    tobas_mission_msgs
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME}_node
  SOURCES ${NODE_TARGETS}
  LINK_LIBRARIES
    tobas_dsp::tobas_dsp
    tobas_node::tobas_node
    tobas_tools::tobas_tools
    tobas_msgs_adapter::tobas_msgs_adapter
    tobas_drone_msgs_adapter::tobas_drone_msgs_adapter
    tobas_mission_items::tobas_mission_items
    tobas_mission_msgs::tobas_mission_msgs
)
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::HealthMonitorNode=health_monitor" "tobas::FailsafeExecutorNode=failsafe_executor"
)

install(
  TARGETS ${PROJECT_NAME}_node
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include
)

ament_package()
