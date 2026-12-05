cmake_minimum_required(VERSION 3.31)
project(tobas_dshot)

find_package(ament_cmake REQUIRED)
find_package(tobas_cmake REQUIRED)

tobas_add_interface_library(
  ${PROJECT_NAME} INCLUDE_DIRECTORIES $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                                      $<INSTALL_INTERFACE:include>
)

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME})
install(DIRECTORY include/${PROJECT_NAME} DESTINATION include)

ament_export_targets(${PROJECT_NAME})

ament_package()
