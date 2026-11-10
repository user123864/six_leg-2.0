cmake_minimum_required(VERSION 3.16)
project(hexapod_safety VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake QUIET)
add_library(hexapod_safety src/safety_supervisor.cpp)
add_library(hexapod_safety::hexapod_safety ALIAS hexapod_safety)
set_target_properties(hexapod_safety PROPERTIES POSITION_INDEPENDENT_CODE ON
  WINDOWS_EXPORT_ALL_SYMBOLS ON)
target_compile_features(hexapod_safety PUBLIC cxx_std_17)
target_include_directories(hexapod_safety PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hexapod_safety PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(DIRECTORY include/ DESTINATION include)
install(TARGETS hexapod_safety EXPORT export_hexapod_safety
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_safety_supervisor test/test_safety_supervisor.cpp)
  target_link_libraries(test_safety_supervisor PRIVATE hexapod_safety)
  add_test(NAME safety_supervisor COMMAND test_safety_supervisor)
  set_tests_properties(safety_supervisor PROPERTIES TIMEOUT 30)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(HEXAPOD_DESCRIPTION_DIR "" CACHE PATH "Description package share directory")
  if(NOT HEXAPOD_DESCRIPTION_DIR)
    if(ament_cmake_FOUND)
      find_package(hexapod_description REQUIRED)
      set(HEXAPOD_DESCRIPTION_DIR "${hexapod_description_DIR}/..")
    else()
      set(HEXAPOD_DESCRIPTION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../hexapod_description")
    endif()
  endif()
  add_test(NAME safety_limits_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/check_limits_contract.py
      --executable $<TARGET_FILE:test_safety_supervisor>
      --urdf "${HEXAPOD_DESCRIPTION_DIR}/urdf/hexapod.urdf.xacro")
  set_tests_properties(safety_limits_contract PROPERTIES TIMEOUT 30)
endif()

if(ament_cmake_FOUND)
  ament_export_targets(export_hexapod_safety HAS_LIBRARY_TARGET)
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  configure_package_config_file(cmake/hexapod_safetyConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_safetyConfig.cmake"
    INSTALL_DESTINATION lib/cmake/hexapod_safety)
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_safetyConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/hexapod_safetyConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_safetyConfigVersion.cmake"
    DESTINATION lib/cmake/hexapod_safety)
  install(EXPORT export_hexapod_safety NAMESPACE hexapod_safety::
    DESTINATION lib/cmake/hexapod_safety)
endif()
