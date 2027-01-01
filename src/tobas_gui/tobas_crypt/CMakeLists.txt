cmake_minimum_required(VERSION 3.31)
project(tobas_crypt)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

set(AMENT_DEPENDENCIES tobas_std_tools)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${AMENT_DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

# Search for libcrypt.
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBCRYPT REQUIRED libcrypt)

include_directories(include ${LIBCRYPT_INCLUDE_DIRS})

tobas_add_static_library(
  ${PROJECT_NAME} SOURCE_GLOBS src/*.cpp LINK_LIBRARIES tobas_std_tools::tobas_std_tools ${LIBCRYPT_LIBRARIES}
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
