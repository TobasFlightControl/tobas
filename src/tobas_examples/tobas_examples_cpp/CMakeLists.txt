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

file(GLOB_RECURSE COMPONENT_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} components/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME}_node
  SOURCES ${COMPONENT_TARGETS}
  LINK_LIBRARIES
    tobas_node::tobas_node tobas_constants::tobas_constants tobas_msgs_adapter::tobas_msgs_adapter
    tobas_command_msgs::tobas_command_msgs tobas_mission_items::tobas_mission_items
    tobas_mission_msgs::tobas_mission_msgs
)
tobas_register_nodes(${PROJECT_NAME}_node "GnssStateCheckerNode=gnss_state_checker")

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
set(TARGETS_TO_INSTALL "")
foreach(file_path IN LISTS NODE_TARGETS)
  get_filename_component(NAME ${file_path} NAME_WE)
  tobas_add_executable(
    ${NAME}
    SOURCES ${file_path}
    LINK_LIBRARIES
      tobas_node::tobas_node tobas_constants::tobas_constants tobas_msgs_adapter::tobas_msgs_adapter
      tobas_command_msgs::tobas_command_msgs tobas_mission_items::tobas_mission_items
      tobas_mission_msgs::tobas_mission_msgs
  )
  list(APPEND TARGETS_TO_INSTALL ${NAME})
endforeach()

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
