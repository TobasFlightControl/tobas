cmake_minimum_required(VERSION 3.31)
project(tobas_fc1xx_ros)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    tobas_dsp
    tobas_ic_drivers
    tobas_node
    tobas_tools
    tobas_msgs_adapter
    tobas_drone_msgs_adapter
    tobas_real_common
    tobas_hal_common
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE NODE_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} nodes/*.cpp)
add_library(${PROJECT_NAME}_node SHARED ${NODE_TARGETS})
tobas_target_defaults(${PROJECT_NAME}_node)
target_link_libraries(
  ${PROJECT_NAME}_node
  tobas_dsp::tobas_dsp
  tobas_ic_drivers::tobas_ic_drivers
  tobas_node::tobas_node
  tobas_tools::tobas_tools
  tobas_msgs_adapter::tobas_msgs_adapter
  tobas_drone_msgs_adapter::tobas_drone_msgs_adapter
  tobas_real_common::tobas_real_common
  tobas_hal_common::tobas_hal_common
)
target_link_options(${PROJECT_NAME}_node PRIVATE -Wl,--no-undefined)
tobas_register_nodes(
  ${PROJECT_NAME}_node
  "tobas::fc1xx::ImuDriverNode=imu_driver"
  "tobas::fc1xx::MagDriverNode=mag_driver"
  "tobas::fc1xx::BaroDriverNode=baro_driver"
  "tobas::fc1xx::GnssDriverNode=gnss_driver"
  "tobas::fc1xx::BatteryDriverNode=battery_driver"
  "tobas::fc1xx::DShotDriverNode=dshot_driver"
  "tobas::fc1xx::PwmDriverNode=pwm_driver"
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
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
