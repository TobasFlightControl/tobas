cmake_minimum_required(VERSION 3.31)
project(tobas_gamepad_ros)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_node tobas_constants tobas_gamepad_core tobas_msgs_adapter)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME} SOURCES ${NODE_TARGETS}
  LINK_LIBRARIES tobas_node::tobas_node tobas_constants::tobas_constants tobas_gamepad_core::tobas_gamepad_core
                 tobas_msgs_adapter::tobas_msgs_adapter
)
tobas_register_nodes(${PROJECT_NAME} "tobas::gamepad::RcInputPublisher=rc_input_publisher")

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_package()
