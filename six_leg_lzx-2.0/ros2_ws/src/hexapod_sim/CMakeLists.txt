cmake_minimum_required(VERSION 3.16)
project(hexapod_sim LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(hexapod_safety REQUIRED)
find_package(hexapod_interfaces REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(MuJoCo REQUIRED)

add_library(hexapod_mujoco_hardware SHARED src/mujoco_system_hardware.cpp)
target_compile_features(hexapod_mujoco_hardware PUBLIC cxx_std_17)
target_include_directories(hexapod_mujoco_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(hexapod_mujoco_hardware PUBLIC hexapod_safety::hexapod_safety
  PRIVATE MuJoCo::MuJoCo)
ament_target_dependencies(hexapod_mujoco_hardware PUBLIC
  ament_index_cpp hardware_interface hexapod_interfaces pluginlib rclcpp rclcpp_lifecycle)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hexapod_mujoco_hardware PRIVATE -Wall -Wextra -Wpedantic)
endif()
# Keep an explicitly selected local SDK usable after colcon installation.
get_filename_component(_mujoco_libdir "${MuJoCo_LIBRARY}" DIRECTORY)
set_target_properties(hexapod_mujoco_hardware PROPERTIES INSTALL_RPATH "${_mujoco_libdir}")
pluginlib_export_plugin_description_file(hardware_interface hexapod_sim_plugins.xml)
install(TARGETS hexapod_mujoco_hardware EXPORT export_hexapod_sim
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(hexapod_description REQUIRED)
  add_test(NAME simulation_description COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/check_sim_description.py
    --description "${hexapod_description_DIR}/..")
  set_tests_properties(simulation_description PROPERTIES TIMEOUT 30)
  add_executable(test_mujoco_hardware test/test_mujoco_hardware.cpp)
  target_link_libraries(test_mujoco_hardware PRIVATE hexapod_mujoco_hardware MuJoCo::MuJoCo)
  ament_target_dependencies(test_mujoco_hardware PUBLIC hardware_interface ament_index_cpp)
  add_test(NAME mujoco_hardware COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/run_hardware_test.py $<TARGET_FILE:test_mujoco_hardware>)
  set_tests_properties(mujoco_hardware PROPERTIES TIMEOUT 60)
endif()
ament_export_targets(export_hexapod_sim HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_index_cpp hardware_interface hexapod_safety
  hexapod_interfaces pluginlib rclcpp rclcpp_lifecycle)
ament_package()
