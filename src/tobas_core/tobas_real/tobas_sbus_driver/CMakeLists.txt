cmake_minimum_required(VERSION 3.31)
project(tobas_sbus_driver)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES Boost tobas_linux tobas_node tobas_msgs)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME} SOURCE_GLOBS src/*.cpp LINK_LIBRARIES Boost::headers tobas_linux::tobas_linux tobas_node::tobas_node
                                                        tobas_msgs::tobas_msgs
)

tobas_add_executables(TARGETS_TO_INSTALL SOURCE_GLOBS examples/*.cpp LINK_LIBRARIES ${PROJECT_NAME})

tobas_add_shared_library(${PROJECT_NAME}_node SOURCE_GLOBS nodes/*.cpp LINK_LIBRARIES ${PROJECT_NAME})
tobas_register_nodes(${PROJECT_NAME}_node "tobas::SbusDriverNode=sbus_driver")

install(
  TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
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
