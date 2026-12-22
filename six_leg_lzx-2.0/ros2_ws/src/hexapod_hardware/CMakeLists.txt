cmake_minimum_required(VERSION 3.8)
project(hexapod_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(hexapod_can REQUIRED)
find_package(hexapod_safety REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(hexapod_system_hardware SHARED
  src/hexapod_system_hardware.cpp
)
target_compile_features(hexapod_system_hardware PUBLIC cxx_std_17)
target_include_directories(hexapod_system_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(hexapod_system_hardware
  hardware_interface
  hexapod_can
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
target_link_libraries(hexapod_system_hardware hexapod_safety::hexapod_safety)

pluginlib_export_plugin_description_file(
  hardware_interface
  hexapod_hardware_plugins.xml
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(hexapod_hardware_vcan_test
    tools/hexapod_hardware_vcan_test.cpp
  )
  target_link_libraries(
    hexapod_hardware_vcan_test
    hexapod_system_hardware
  )
  ament_target_dependencies(hexapod_hardware_vcan_test
    hardware_interface
    hexapod_can
    rclcpp
    rclcpp_lifecycle
  )
  install(
    TARGETS hexapod_hardware_vcan_test
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS hexapod_system_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_hexapod_system_hardware
    test/test_hexapod_system_hardware.cpp
  )
  target_link_libraries(
    test_hexapod_system_hardware
    hexapod_system_hardware
  )
  ament_target_dependencies(test_hexapod_system_hardware
    hardware_interface
    rclcpp
    rclcpp_lifecycle
  )
  add_test(
    NAME hexapod_system_hardware
    COMMAND test_hexapod_system_hardware
      "${hexapod_can_DIR}/../config/motors.yaml"
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  hexapod_can
  hexapod_safety
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
ament_export_include_directories(include)
ament_export_libraries(hexapod_system_hardware)
ament_package()
