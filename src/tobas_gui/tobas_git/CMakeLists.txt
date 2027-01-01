cmake_minimum_required(VERSION 3.31)
project(tobas_git)

find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

find_package(ament_cmake REQUIRED)

# Search for libgit2.
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBGIT2 REQUIRED libgit2)

include_directories(include ${LIBGIT2_INCLUDE_DIRS})

tobas_add_static_library(${PROJECT_NAME} SOURCE_GLOBS src/*.cpp LINK_LIBRARIES ${LIBGIT2_LIBRARIES})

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
