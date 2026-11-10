#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "hexapod_hardware::hexapod_system_hardware" for configuration ""
set_property(TARGET hexapod_hardware::hexapod_system_hardware APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(hexapod_hardware::hexapod_system_hardware PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libhexapod_system_hardware.so"
  IMPORTED_SONAME_NOCONFIG "libhexapod_system_hardware.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS hexapod_hardware::hexapod_system_hardware )
list(APPEND _IMPORT_CHECK_FILES_FOR_hexapod_hardware::hexapod_system_hardware "${_IMPORT_PREFIX}/lib/libhexapod_system_hardware.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
