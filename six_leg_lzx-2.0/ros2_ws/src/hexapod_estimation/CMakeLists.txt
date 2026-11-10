cmake_minimum_required(VERSION 3.16)
project(hexapod_estimation VERSION 0.1.0 LANGUAGES CXX)
find_package(ament_cmake QUIET)
find_package(Eigen3 REQUIRED)
add_library(hexapod_estimation src/imu_interface.cpp)
add_library(hexapod_estimation::hexapod_estimation ALIAS hexapod_estimation)
set_target_properties(hexapod_estimation PROPERTIES
  POSITION_INDEPENDENT_CODE ON WINDOWS_EXPORT_ALL_SYMBOLS ON)
target_compile_features(hexapod_estimation PUBLIC cxx_std_17)
target_include_directories(hexapod_estimation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(hexapod_estimation PUBLIC Eigen3::Eigen)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hexapod_estimation PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(DIRECTORY include/ DESTINATION include)
install(TARGETS hexapod_estimation EXPORT export_hexapod_estimation
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
include(CTest)
if(BUILD_TESTING)
  add_executable(test_imu_interface test/test_imu_interface.cpp)
  target_link_libraries(test_imu_interface PRIVATE hexapod_estimation)
  add_test(NAME imu_interface COMMAND test_imu_interface)
  set_tests_properties(imu_interface PROPERTIES TIMEOUT 30)
endif()
if(ament_cmake_FOUND)
  ament_export_targets(export_hexapod_estimation HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3)
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  configure_package_config_file(cmake/hexapod_estimationConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_estimationConfig.cmake"
    INSTALL_DESTINATION lib/cmake/hexapod_estimation)
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_estimationConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/hexapod_estimationConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_estimationConfigVersion.cmake"
    DESTINATION lib/cmake/hexapod_estimation)
  install(EXPORT export_hexapod_estimation NAMESPACE hexapod_estimation::
    DESTINATION lib/cmake/hexapod_estimation)
endif()
