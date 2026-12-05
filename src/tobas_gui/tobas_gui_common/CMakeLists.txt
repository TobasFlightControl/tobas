cmake_minimum_required(VERSION 3.31)
project(tobas_gui_common)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES
    Qt6Core
    Qt6Widgets
    tobas_std_tools
    tobas_yaml_tools
    tobas_linux
    tobas_constants
    tobas_version
    tobas_ssh_client
    tobas_colcon_cpp
    tobas_qt_tools
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_definitions(-DQT_NO_KEYWORDS)
set(CMAKE_AUTOMOC ON)

include_directories(include)

tobas_add_static_library(
  ${PROJECT_NAME}
  SOURCE_GLOBS src/*.cpp include/*.hpp
  LINK_LIBRARIES
    Qt6::Core
    Qt6::Widgets
    tobas_std_tools::tobas_std_tools
    tobas_yaml_tools::tobas_yaml_tools
    tobas_linux::tobas_linux
    tobas_constants::tobas_constants
    tobas_version::tobas_version
    tobas_ssh_client::tobas_ssh_client
    tobas_colcon_cpp::tobas_colcon_cpp
    tobas_qt_tools::tobas_qt_tools
)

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
ament_export_dependencies(${AMENT_DEPENDENCIES})

ament_package()
