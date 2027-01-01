cmake_minimum_required(VERSION 3.31)
project(tobas_version)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gen_version_h REQUIRED)

include_directories(include)

tobas_add_interface_library(${PROJECT_NAME})
ament_generate_version_header(${PROJECT_NAME} HEADER_PATH "${PROJECT_NAME}/version.h" INSTALL_PATH "include")

tobas_add_executables(TARGETS_TO_INSTALL SOURCE_GLOBS examples/*.cpp LINK_LIBRARIES ${PROJECT_NAME})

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

ament_package()
