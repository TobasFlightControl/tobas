cmake_minimum_required(VERSION 3.31)
project(tobas_keyboard_teleop)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_keyboard tobas_node tobas_msgs_adapter tobas_command_msgs_adapter tobas_mission_items
                       tobas_mission_msgs
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_executables(
  TARGETS_TO_INSTALL
  SOURCE_GLOBS nodes/*.cpp
  LINK_LIBRARIES
    tobas_keyboard::tobas_keyboard tobas_node::tobas_node tobas_msgs_adapter::tobas_msgs_adapter
    tobas_command_msgs_adapter::tobas_command_msgs_adapter tobas_mission_items::tobas_mission_items
    tobas_mission_msgs::tobas_mission_msgs
)

install(TARGETS ${TARGETS_TO_INSTALL} DESTINATION lib/${PROJECT_NAME})

ament_package()
