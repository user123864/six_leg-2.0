cmake_minimum_required(VERSION 3.8)
project(hexapod_controllers LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(hexapod_interfaces REQUIRED)
find_package(hexapod_safety REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

add_library(motor_command_controller SHARED
  src/motor_command_controller.cpp
)
target_compile_features(motor_command_controller PUBLIC cxx_std_17)
target_include_directories(motor_command_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(motor_command_controller PUBLIC hexapod_safety::hexapod_safety)

ament_target_dependencies(motor_command_controller PUBLIC
  controller_interface
  hardware_interface
  hexapod_interfaces
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

pluginlib_export_plugin_description_file(
  controller_interface
  hexapod_controllers_plugins.xml
)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS motor_command_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_motor_command_controller
    test/test_motor_command_controller.cpp
  )
  target_link_libraries(
    test_motor_command_controller
    motor_command_controller
  )
  ament_target_dependencies(test_motor_command_controller
    hexapod_interfaces
  )
  add_test(
    NAME motor_command_controller
    COMMAND test_motor_command_controller
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hexapod_safety
  nav_msgs
  controller_interface
  hardware_interface
  hexapod_interfaces
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)
ament_export_include_directories(include)
ament_export_libraries(motor_command_controller)
ament_package()
