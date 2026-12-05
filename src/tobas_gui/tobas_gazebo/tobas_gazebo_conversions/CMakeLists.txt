cmake_minimum_required(VERSION 3.31)
project(tobas_gazebo_conversions)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES gz_math_vendor gz-math gz_msgs_vendor gz-msgs geometry_msgs tobas_kdl)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

file(GLOB_RECURSE LIB_TARGETS CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR} src/*.cpp)
tobas_add_static_library(
  ${PROJECT_NAME} SOURCES ${LIB_TARGETS} LINK_LIBRARIES gz-math::gz-math gz-msgs::gz-msgs geometry_msgs::geometry_msgs
                                                        tobas_kdl::tobas_kdl
)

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
