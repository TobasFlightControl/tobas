cmake_minimum_required(VERSION 3.31)
project(tobas_ntrip_client)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    Boost
    std_srvs
    tobas_constants
    tobas_kdl
    tobas_linux
    tobas_msgs_adapter
    tobas_node
    tobas_property_tree
    tobas_real_common
    tobas_real_msgs
    tobas_std_tools
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME} SOURCE_GLOBS src/*.cpp
  LINK_LIBRARIES Boost::headers tobas_constants::tobas_constants tobas_kdl::tobas_kdl
                 tobas_msgs_adapter::tobas_msgs_adapter tobas_node::tobas_node tobas_std_tools::tobas_std_tools
)

tobas_add_shared_library(
  ${PROJECT_NAME}_node SOURCE_GLOBS nodes/*.cpp
  LINK_LIBRARIES ${PROJECT_NAME} std_srvs::std_srvs tobas_linux::tobas_linux tobas_property_tree::tobas_property_tree
                 tobas_real_common::tobas_real_common tobas_real_msgs::tobas_real_msgs
)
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

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
