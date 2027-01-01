cmake_minimum_required(VERSION 3.31)
project(tobas_fc3xx_ros)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    tobas_ic_drivers
    tobas_tools
    tobas_node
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

tobas_add_shared_library(
  ${PROJECT_NAME}_node
  SOURCE_GLOBS nodes/*.cpp
  LINK_LIBRARIES
    tobas_ic_drivers::tobas_ic_drivers
    tobas_tools::tobas_tools
    tobas_node::tobas_node
    tobas_msgs_adapter::tobas_msgs_adapter
    tobas_drone_msgs_adapter::tobas_drone_msgs_adapter
    tobas_real_common::tobas_real_common
    tobas_hal_common::tobas_hal_common
)
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::fc3xx::BaroDriverNode=baro_driver" "tobas::fc3xx::DShotDriverNode=dshot_driver"
  "tobas::fc3xx::GnssDriverNode=gnss_driver" "tobas::fc3xx::MagDriverNode=mag_driver"
  "tobas::fc3xx::PwmBattImuDriverNode=pwm_batt_imu_driver"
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
