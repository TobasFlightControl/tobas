cmake_minimum_required(VERSION 3.31)
project(tobas_connection_monitor)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_node tobas_constants tobas_msgs)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME}_node SOURCES ${NODE_TARGETS} LINK_LIBRARIES tobas_node::tobas_node tobas_constants::tobas_constants
                                                              tobas_msgs::tobas_msgs
)
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::HeartbeatSenderNode=heartbeat_sender" "tobas::HeartbeatReceiverNode=heartbeat_receiver"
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
