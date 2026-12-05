cmake_minimum_required(VERSION 3.31)
project(tobas_ic_drivers_ros)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES rclcpp rclcpp_components geometry_msgs tobas_ic_drivers)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
tobas_add_shared_library(
  ${PROJECT_NAME}_node SOURCES ${NODE_TARGETS}
  LINK_LIBRARIES rclcpp::rclcpp rclcpp_components::component geometry_msgs::geometry_msgs
                 tobas_ic_drivers::tobas_ic_drivers
)
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::Bmm150PublisherNode=bmm150_publisher" "tobas::Bmm350PublisherNode=bmm350_publisher"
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

ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
