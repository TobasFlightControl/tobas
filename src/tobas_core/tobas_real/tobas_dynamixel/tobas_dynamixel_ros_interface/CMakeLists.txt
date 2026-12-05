cmake_minimum_required(VERSION 3.31)
project(tobas_dynamixel_ros_interface)

find_package(ament_cmake REQUIRED)
find_package(tobas_cmake REQUIRED)

tobas_add_interface_library(${PROJECT_NAME})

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

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
