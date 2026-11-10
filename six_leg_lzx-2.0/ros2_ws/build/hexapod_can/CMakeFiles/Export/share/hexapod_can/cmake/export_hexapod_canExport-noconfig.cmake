#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "hexapod_can::motor_can_converter" for configuration ""
set_property(TARGET hexapod_can::motor_can_converter APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hexapod_can::motor_can_converter PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_NOCONFIG "CXX"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libmotor_can_converter.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS hexapod_can::motor_can_converter )
list(APPEND _IMPORT_CHECK_FILES_FOR_hexapod_can::motor_can_converter "${_IMPORT_PREFIX}/lib/libmotor_can_converter.a" )

# Import target "hexapod_can::motor_bus_config" for configuration ""
set_property(TARGET hexapod_can::motor_bus_config APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hexapod_can::motor_bus_config PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_NOCONFIG "CXX"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libmotor_bus_config.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS hexapod_can::motor_bus_config )
list(APPEND _IMPORT_CHECK_FILES_FOR_hexapod_can::motor_bus_config "${_IMPORT_PREFIX}/lib/libmotor_bus_config.a" )

# Import target "hexapod_can::socket_can_interface" for configuration ""
set_property(TARGET hexapod_can::socket_can_interface APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hexapod_can::socket_can_interface PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_NOCONFIG "CXX"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libsocket_can_interface.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS hexapod_can::socket_can_interface )
list(APPEND _IMPORT_CHECK_FILES_FOR_hexapod_can::socket_can_interface "${_IMPORT_PREFIX}/lib/libsocket_can_interface.a" )

# Import target "hexapod_can::dual_can_motor_manager" for configuration ""
set_property(TARGET hexapod_can::dual_can_motor_manager APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hexapod_can::dual_can_motor_manager PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_NOCONFIG "CXX"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libdual_can_motor_manager.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS hexapod_can::dual_can_motor_manager )
list(APPEND _IMPORT_CHECK_FILES_FOR_hexapod_can::dual_can_motor_manager "${_IMPORT_PREFIX}/lib/libdual_can_motor_manager.a" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
