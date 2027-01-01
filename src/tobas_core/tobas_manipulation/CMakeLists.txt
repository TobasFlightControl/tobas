cmake_minimum_required(VERSION 3.31)
project(tobas_manipulation)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_node tobas_tools tobas_msgs_adapter tobas_drone_msgs_adapter)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME} SOURCE_GLOBS src/*.cpp
  LINK_LIBRARIES tobas_node::tobas_node tobas_tools::tobas_tools tobas_msgs_adapter::tobas_msgs_adapter
                 tobas_drone_msgs_adapter::tobas_drone_msgs_adapter
)

tobas_add_shared_library(${PROJECT_NAME}_node SOURCE_GLOBS nodes/*.cpp LINK_LIBRARIES ${PROJECT_NAME})
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::manipulation::PositionControllerNode=position_controller"
  "tobas::manipulation::VelocityControllerNode=velocity_controller"
  "tobas::manipulation::EffortControllerNode=effort_controller"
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
