#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "hexapod_controllers::motor_command_controller" for configuration ""
set_property(TARGET hexapod_controllers::motor_command_controller APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hexapod_controllers::motor_command_controller PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libmotor_command_controller.so"
  IMPORTED_SONAME_NOCONFIG "libmotor_command_controller.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS hexapod_controllers::motor_command_controller )
list(APPEND _IMPORT_CHECK_FILES_FOR_hexapod_controllers::motor_command_controller "${_IMPORT_PREFIX}/lib/libmotor_command_controller.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
