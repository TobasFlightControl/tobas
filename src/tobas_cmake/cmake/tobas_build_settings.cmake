include_guard(GLOBAL)

# Default single-configuration builds to Release, preserving an explicitly selected configuration.
function(tobas_default_build_type)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type (default Release)" FORCE)
  endif()
endfunction()

# Apply project requirements only to this compiled target, without exporting warnings to its consumers.
function(tobas_target_defaults target)
  if(arg_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR "Unknown tobas_target_defaults arguments: ${arg_UNPARSED_ARGUMENTS}")
  endif()
  set_target_properties(
    ${target}
    PROPERTIES CXX_STANDARD 23
               CXX_STANDARD_REQUIRED ON
               CXX_EXTENSIONS OFF
               POSITION_INDEPENDENT_CODE ON
  )
  target_compile_options(
    ${target} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic;-Wshadow;-Wswitch-enum;-Werror>"
  )
endfunction()

# Add recursively discovered source files to the calling wrapper's source list.
macro(_tobas_expand_source_globs)
  if(DEFINED arg_SOURCE_GLOBS)
    file(GLOB_RECURSE globbed_sources CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" ${arg_SOURCE_GLOBS})
    list(APPEND arg_SOURCES ${globbed_sources})
  endif()
endmacro()

# Read the calling wrapper's arguments so quoted lists reach CMake intact.
macro(_tobas_parse_target_arguments)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES;SOURCE_GLOBS;LINK_LIBRARIES")
  if((NOT DEFINED arg_SOURCES AND NOT DEFINED arg_SOURCE_GLOBS) OR arg_UNPARSED_ARGUMENTS
     OR arg_KEYWORDS_MISSING_VALUES
  )
    message(FATAL_ERROR "Expected SOURCES or SOURCE_GLOBS and optional LINK_LIBRARIES in ${CMAKE_CURRENT_FUNCTION}()")
  endif()

  _tobas_expand_source_globs()
endmacro()

# Keep CMake's link-library argument order and scope.
function(_tobas_add_target target target_type sources libraries)
  if(target_type STREQUAL "EXECUTABLE")
    add_executable("${target}" ${sources})
  else()
    add_library("${target}" ${target_type} ${sources})
  endif()
  tobas_target_defaults("${target}")
  if(NOT "${libraries}" STREQUAL "")
    target_link_libraries("${target}" ${libraries})
  endif()
endfunction()

# Create a static library with Tobas defaults and optional link dependencies.
function(tobas_add_static_library target)
  _tobas_parse_target_arguments()
  _tobas_add_target("${target}" STATIC "${arg_SOURCES}" "${arg_LINK_LIBRARIES}")
endfunction()

# Create a shared library that rejects undefined symbols at link time.
function(tobas_add_shared_library target)
  _tobas_parse_target_arguments()
  _tobas_add_target("${target}" SHARED "${arg_SOURCES}" "${arg_LINK_LIBRARIES}")
  target_link_options("${target}" PRIVATE "LINKER:--no-undefined")
endfunction()

# Create an interface library and publish its include directories and link dependencies.
function(tobas_add_interface_library target)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES;SOURCE_GLOBS;INCLUDE_DIRECTORIES;LINK_LIBRARIES")
  if(arg_UNPARSED_ARGUMENTS OR arg_KEYWORDS_MISSING_VALUES)
    message(FATAL_ERROR "Invalid arguments in tobas_add_interface_library()")
  endif()

  _tobas_expand_source_globs()
  add_library("${target}" INTERFACE ${arg_SOURCES})
  if(DEFINED arg_INCLUDE_DIRECTORIES)
    target_include_directories("${target}" INTERFACE ${arg_INCLUDE_DIRECTORIES})
  endif()
  if(DEFINED arg_LINK_LIBRARIES)
    target_link_libraries("${target}" INTERFACE ${arg_LINK_LIBRARIES})
  endif()
endfunction()

# Create an executable with Tobas defaults and optional link dependencies.
function(tobas_add_executable target)
  _tobas_parse_target_arguments()
  _tobas_add_target("${target}" EXECUTABLE "${arg_SOURCES}" "${arg_LINK_LIBRARIES}")
endfunction()

# Create one executable per source and return the target names to the caller.
function(tobas_add_executables output)
  _tobas_parse_target_arguments()
  set(targets "")
  foreach(source IN LISTS arg_SOURCES)
    get_filename_component(target "${source}" NAME_WE)
    _tobas_add_target("${target}" EXECUTABLE "${source}" "${arg_LINK_LIBRARIES}")
    list(APPEND targets "${target}")
  endforeach()
  set(${output} "${targets}" PARENT_SCOPE)
endfunction()

# Register plugin=executable pairs and apply Tobas defaults to the generated executables.
function(tobas_register_nodes library)
  if(NOT COMMAND rclcpp_components_register_node)
    message(FATAL_ERROR "Call find_package(rclcpp_components REQUIRED) before tobas_register_nodes()")
  endif()
  if("${ARGN}" STREQUAL "")
    message(FATAL_ERROR "tobas_register_nodes() requires at least one plugin=executable pair")
  endif()

  foreach(registration IN LISTS ARGN)
    if(NOT registration MATCHES "^([^=]+)=([^=]+)$")
      message(FATAL_ERROR "Expected plugin=executable in tobas_register_nodes(), got '${registration}'")
    endif()
    set(plugin_name "${CMAKE_MATCH_1}")
    set(executable_name "${CMAKE_MATCH_2}")
    rclcpp_components_register_node("${library}" PLUGIN "${plugin_name}" EXECUTABLE "${executable_name}")
    tobas_target_defaults("${executable_name}")
  endforeach()
endfunction()
