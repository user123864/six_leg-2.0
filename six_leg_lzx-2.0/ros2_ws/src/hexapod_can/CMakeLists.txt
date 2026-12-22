cmake_minimum_required(VERSION 3.8)
project(hexapod_can LANGUAGES CXX)

# These static libraries are also linked into the shared ros2_control
# hardware plugin, so their object files must be position independent.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)

# Pure C++ protocol library. It intentionally has no rclcpp or SocketCAN
# dependency so the byte-level codec remains deterministic and easy to test.
add_library(motor_can_converter
  src/motor_can_converter.cpp
)
target_compile_features(motor_can_converter PUBLIC cxx_std_17)
target_include_directories(motor_can_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(motor_bus_config
  src/motor_bus_config.cpp
)
target_compile_features(motor_bus_config PUBLIC cxx_std_17)
target_include_directories(motor_bus_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(motor_bus_config PUBLIC
  motor_can_converter
  yaml-cpp
)

set(hexapod_can_libraries
  motor_can_converter
  motor_bus_config
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_library(socket_can_interface
    src/socket_can_interface.cpp
  )
  target_compile_features(socket_can_interface PUBLIC cxx_std_17)
  target_include_directories(socket_can_interface PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  add_library(dual_can_motor_manager
    src/dual_can_motor_manager.cpp
  )
  target_compile_features(dual_can_motor_manager PUBLIC cxx_std_17)
  target_include_directories(dual_can_motor_manager PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(dual_can_motor_manager PUBLIC
    motor_bus_config
    motor_can_converter
    socket_can_interface
  )

  list(APPEND hexapod_can_libraries
    socket_can_interface
    dual_can_motor_manager
  )
endif()

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  TARGETS ${hexapod_can_libraries}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

add_executable(motor_config_check tools/motor_config_check.cpp)
target_link_libraries(motor_config_check PRIVATE motor_bus_config)
install(TARGETS motor_config_check RUNTIME DESTINATION lib/${PROJECT_NAME})

option(HEXAPOD_CAN_BUILD_EXAMPLES "Build the standalone CAN codec example" OFF)
if(HEXAPOD_CAN_BUILD_EXAMPLES)
  add_executable(motor_can_converter_example
    examples/motor_can_converter_example.cpp
  )
  target_link_libraries(motor_can_converter_example PRIVATE motor_can_converter)
endif()

if(TARGET socket_can_interface)
  add_executable(socket_can_vcan_test
    tools/socket_can_vcan_test.cpp
  )
  target_link_libraries(socket_can_vcan_test PRIVATE socket_can_interface)
  install(
    TARGETS socket_can_vcan_test
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(TARGET dual_can_motor_manager)
  add_executable(dual_can_motor_manager_vcan_test
    tools/dual_can_motor_manager_vcan_test.cpp
  )
  target_link_libraries(
    dual_can_motor_manager_vcan_test
    PRIVATE dual_can_motor_manager
  )
  install(
    TARGETS dual_can_motor_manager_vcan_test
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_motor_can_converter
    test/test_motor_can_converter.cpp
  )
  target_link_libraries(test_motor_can_converter PRIVATE motor_can_converter)
  add_test(NAME motor_can_converter COMMAND test_motor_can_converter)

  add_executable(test_motor_bus_config
    test/test_motor_bus_config.cpp
  )
  target_link_libraries(test_motor_bus_config PRIVATE motor_bus_config)
  add_test(
    NAME motor_bus_config
    COMMAND test_motor_bus_config
      ${CMAKE_CURRENT_SOURCE_DIR}/config/motors.yaml
  )
  add_test(NAME motor_config_check COMMAND motor_config_check
    ${CMAKE_CURRENT_SOURCE_DIR}/config/motors.yaml)

  if(TARGET socket_can_interface)
    add_executable(test_socket_can_interface
      test/test_socket_can_interface.cpp
    )
    target_link_libraries(test_socket_can_interface PRIVATE socket_can_interface)
    add_test(NAME socket_can_interface COMMAND test_socket_can_interface)
  endif()

  if(TARGET dual_can_motor_manager)
    add_executable(test_dual_can_motor_manager
      test/test_dual_can_motor_manager.cpp
    )
    target_link_libraries(test_dual_can_motor_manager PRIVATE dual_can_motor_manager)
    add_test(
      NAME dual_can_motor_manager
      COMMAND test_dual_can_motor_manager
        ${CMAKE_CURRENT_SOURCE_DIR}/config/motors.yaml
    )
  endif()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME motor_mapping
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_motor_mapping.py
      --config ${CMAKE_CURRENT_SOURCE_DIR}/config/motors.yaml
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp)
ament_export_include_directories(include)
ament_export_libraries(${hexapod_can_libraries})
ament_package()
