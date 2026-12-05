cmake_minimum_required(VERSION 3.31)
project(tobas_planar_multi_controller)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_trajectory_generation tobas_node tobas_tools tobas_kdl_msgs_adapter
                       tobas_drone_msgs_adapter tobas_debug_msgs_adapter
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME}
  SOURCE_GLOBS src/*.cpp
  LINK_LIBRARIES
    tobas_trajectory_generation::tobas_trajectory_generation tobas_node::tobas_node tobas_tools::tobas_tools
    tobas_kdl_msgs_adapter::tobas_kdl_msgs_adapter tobas_drone_msgs_adapter::tobas_drone_msgs_adapter
    tobas_debug_msgs_adapter::tobas_debug_msgs_adapter
)

tobas_add_shared_library(${PROJECT_NAME}_node SOURCE_GLOBS nodes/*.cpp LINK_LIBRARIES ${PROJECT_NAME})
tobas_register_nodes(${PROJECT_NAME}_node "tobas::planar_multicopter::ControllerNode=controller")

install(
  TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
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
