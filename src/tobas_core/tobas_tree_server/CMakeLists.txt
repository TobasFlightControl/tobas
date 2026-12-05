cmake_minimum_required(VERSION 3.31)
project(tobas_tree_server)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_kdl tobas_kdl_parser tobas_kdl_msgs_adapter tobas_node tobas_constants tobas_msgs)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME}_node SOURCES ${NODE_TARGETS}
  LINK_LIBRARIES tobas_kdl::tobas_kdl tobas_kdl_parser::tobas_kdl_parser tobas_kdl_msgs_adapter::tobas_kdl_msgs_adapter
                 tobas_node::tobas_node tobas_constants::tobas_constants tobas_msgs::tobas_msgs
)
tobas_register_nodes(${PROJECT_NAME}_node "tobas::TreeServerNode=tree_server")

install(
  TARGETS ${PROJECT_NAME}_node
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include
)

ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
