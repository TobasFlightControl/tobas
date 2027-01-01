cmake_minimum_required(VERSION 3.31)
project(tobas_debug_tools)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    tobas_constants
    tobas_dsp
    tobas_msgs
    tobas_msgs_adapter
    tobas_node
    tobas_ntrip_client
    tobas_real_common
    tobas_real_msgs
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
    tobas_constants::tobas_constants
    tobas_dsp::tobas_dsp
    tobas_msgs::tobas_msgs
    tobas_msgs_adapter::tobas_msgs_adapter
    tobas_node::tobas_node
    tobas_ntrip_client::tobas_ntrip_client
    tobas_real_common::tobas_real_common
    tobas_real_msgs::tobas_real_msgs
)
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::ImuNoiseFilter=imu_noise_filter"
  "tobas::MatrixEulerConverterNode=matrix_euler_converter" "tobas::RtcmCorrectionAnalyzerNode=rtcm_correction_analyzer"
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
