cmake_minimum_required(VERSION 3.31)
project(tobas_examples_cpp)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_node tobas_constants tobas_msgs_adapter tobas_command_msgs tobas_mission_items
                       tobas_mission_msgs
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_shared_library(
  ${PROJECT_NAME}_node
  SOURCE_GLOBS components/*.cpp
  LINK_LIBRARIES
    tobas_node::tobas_node tobas_constants::tobas_constants tobas_msgs_adapter::tobas_msgs_adapter
    tobas_command_msgs::tobas_command_msgs tobas_mission_items::tobas_mission_items
    tobas_mission_msgs::tobas_mission_msgs
)
tobas_register_nodes(${PROJECT_NAME}_node "GnssStateCheckerNode=gnss_state_checker")

tobas_add_executables(
  TARGETS_TO_INSTALL
  SOURCE_GLOBS nodes/*.cpp
  LINK_LIBRARIES
    tobas_node::tobas_node tobas_constants::tobas_constants tobas_msgs_adapter::tobas_msgs_adapter
    tobas_command_msgs::tobas_command_msgs tobas_mission_items::tobas_mission_items
    tobas_mission_msgs::tobas_mission_msgs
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
install(TARGETS ${TARGETS_TO_INSTALL} DESTINATION lib/${PROJECT_NAME})

ament_package()
