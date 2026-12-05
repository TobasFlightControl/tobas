# CMake Code Style

Use `tobas_cmake` for shared C++ build requirements.
Declare it as a `buildtool_depend` in `package.xml`, so colcon builds it before configuring the package.

```cmake
cmake_minimum_required(VERSION 3.31)
project(tobas_example)

find_package(ament_cmake REQUIRED)
find_package(tobas_cmake REQUIRED)
tobas_default_build_type()

tobas_add_static_library(${PROJECT_NAME} SOURCES src/example.cpp)
```

Call `tobas_target_defaults()` when defining a compiled library or executable directly, including examples and tests.
It selects C++23 without compiler extensions, enables position independent code,
and applies the Tobas warning policy to that target's C++ sources.
It leaves dependency targets, interface libraries, and consumer compiler flags alone.
Keep package-specific options alongside the target that needs them.

Use `tobas_add_static_library()` for static libraries and `tobas_add_shared_library()` for
shared libraries that must resolve all symbols at link time. Use `tobas_add_executable()`
for executables built from source files.
All three apply `tobas_target_defaults()` and accept dependencies through the optional `LINK_LIBRARIES` keyword.

Use `SOURCES` for explicit paths and `SOURCE_GLOBS` for patterns relative to the current source directory.
The helpers expand patterns recursively and reconfigure when the matching files change.
Use `tobas_add_executables()` to build one executable per source file and collect the target names for installation.

```cmake
tobas_add_shared_library(
  ${PROJECT_NAME}_node SOURCE_GLOBS nodes/*.cpp LINK_LIBRARIES tobas_node::tobas_node
)
tobas_add_executable(example SOURCES src/main.cpp LINK_LIBRARIES ${PROJECT_NAME})
tobas_add_executables(
  example_targets SOURCE_GLOBS examples/*.cpp LINK_LIBRARIES ${PROJECT_NAME}
)
install(TARGETS ${example_targets} DESTINATION lib/${PROJECT_NAME})
```

Use `tobas_add_interface_library()` for header-only targets. Its optional
`INCLUDE_DIRECTORIES` and `LINK_LIBRARIES` arguments publish usage requirements to consumers.
`SOURCES` and `SOURCE_GLOBS` are optional too.

```cmake
tobas_add_interface_library(
  ${PROJECT_NAME}
  INCLUDE_DIRECTORIES $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>
)
```

After finding `rclcpp_components`, use `tobas_register_nodes()` to register one or more
plugins from a shared library and generate their standalone executables.
Pass one `plugin=executable` pair per node. The wrapper applies `tobas_target_defaults()`
to each generated executable.

```cmake
tobas_register_nodes(
  ${PROJECT_NAME}_node "tobas::HealthMonitorNode=health_monitor" "tobas::FailsafeExecutorNode=failsafe_executor"
)
```

`tobas_default_build_type()` selects Release only for single-configuration builds without an explicit build type.
It preserves Debug and multi-configuration generators.
