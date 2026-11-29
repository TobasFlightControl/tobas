cmake_minimum_required(VERSION 3.31)
project(tobas_hardware_common)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    tobas_constants
    tobas_drone_core
    tobas_drone_msgs_adapter
    tobas_dshot
    tobas_dsp
    tobas_ic_drivers
    tobas_kdl
    tobas_mcu_driver
    tobas_msgs
    tobas_msgs_adapter
    tobas_node
    tobas_real_common
    tobas_time_tools
    tobas_tools
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE LIB_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} src/*.cpp)
add_library(${PROJECT_NAME} STATIC ${LIB_TARGETS})
tobas_target_defaults(${PROJECT_NAME})
target_link_libraries(
  ${PROJECT_NAME}
  tobas_constants::tobas_constants
  tobas_drone_core::tobas_drone_core
  tobas_drone_msgs_adapter::tobas_drone_msgs_adapter
  tobas_dshot::tobas_dshot
  tobas_dsp::tobas_dsp
  tobas_ic_drivers::tobas_ic_drivers
  tobas_kdl::tobas_kdl
  tobas_mcu_driver::tobas_mcu_driver
  tobas_msgs::tobas_msgs
  tobas_msgs_adapter::tobas_msgs_adapter
  tobas_node::tobas_node
  tobas_real_common::tobas_real_common
  tobas_time_tools::tobas_time_tools
  tobas_tools::tobas_tools
)

file(GLOB_RECURSE EXEC_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} examples/*.cpp)
set(TARGETS_TO_INSTALL "")
foreach(file_path IN LISTS EXEC_TARGETS)
  get_filename_component(NAME ${file_path} NAME_WE)
  add_executable(${NAME} ${file_path})
  tobas_target_defaults(${NAME})
  target_link_libraries(${NAME} ${PROJECT_NAME})
  list(APPEND TARGETS_TO_INSTALL ${NAME})
endforeach()

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include
)
install(DIRECTORY include/${PROJECT_NAME} DESTINATION include)
install(TARGETS ${TARGETS_TO_INSTALL} DESTINATION lib/${PROJECT_NAME})

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
