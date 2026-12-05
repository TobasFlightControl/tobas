cmake_minimum_required(VERSION 3.31)
project(tobas_fc1xx_test)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_ic_drivers tobas_sbus_driver tobas_mcu_driver)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_executables(
  TARGETS_TO_INSTALL SOURCE_GLOBS test/*.cpp
  LINK_LIBRARIES tobas_ic_drivers::tobas_ic_drivers tobas_sbus_driver::tobas_sbus_driver
                 tobas_mcu_driver::tobas_mcu_driver
)

install(TARGETS ${TARGETS_TO_INSTALL} DESTINATION lib/${PROJECT_NAME})

ament_package()
