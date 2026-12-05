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
