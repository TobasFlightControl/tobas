cmake_minimum_required(VERSION 3.31)
project(tobas_ntrip_client)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES Boost tobas_constants tobas_kdl tobas_msgs_adapter tobas_node tobas_std_tools)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE LIB_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} src/*.cpp)
tobas_add_static_library(
  ${PROJECT_NAME} SOURCES ${LIB_TARGETS}
  LINK_LIBRARIES Boost::headers tobas_constants::tobas_constants tobas_kdl::tobas_kdl
                 tobas_msgs_adapter::tobas_msgs_adapter tobas_node::tobas_node tobas_std_tools::tobas_std_tools
)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(${PROJECT_NAME}_node SOURCES ${NODE_TARGETS} LINK_LIBRARIES ${PROJECT_NAME})
tobas_register_nodes(${PROJECT_NAME}_node "tobas::ntrip::NtripClientNode=ntrip_client")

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
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
