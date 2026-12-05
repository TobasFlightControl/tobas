cmake_minimum_required(VERSION 3.31)
project(tobas_fake_publishers)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_node tobas_constants tobas_msgs_adapter)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME}_node SOURCES ${NODE_TARGETS} LINK_LIBRARIES tobas_node::tobas_node tobas_constants::tobas_constants
                                                              tobas_msgs_adapter::tobas_msgs_adapter
)
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::FakeBattPublisherNode=fake_batt_publisher"
  "tobas::FakeGnssPublisherNode=fake_gnss_publisher" "tobas::FakeRcInputPublisherNode=fake_rcin_publisher"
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
