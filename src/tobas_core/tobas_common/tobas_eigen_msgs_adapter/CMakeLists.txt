cmake_minimum_required(VERSION 3.31)
project(tobas_eigen_msgs_adapter)

set(AMENT_DEPENDENCIES Eigen3 tobas_eigen_msgs)

find_package(ament_cmake REQUIRED)
find_package(tobas_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

tobas_add_interface_library(${PROJECT_NAME} LINK_LIBRARIES Eigen3::Eigen tobas_eigen_msgs::tobas_eigen_msgs)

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
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
