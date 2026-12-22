cmake_minimum_required(VERSION 3.16)
project(hexapod_estimation_ros LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(hexapod_estimation REQUIRED)

# hexapod_estimation supports both an ament build and a standalone CMake build.
# The exported target name differs slightly between those two paths.
if(TARGET hexapod_estimation::hexapod_estimation)
  set(estimation_target hexapod_estimation::hexapod_estimation)
elseif(TARGET hexapod_estimation)
  set(estimation_target hexapod_estimation)
else()
  message(FATAL_ERROR "hexapod_estimation exported no linkable target")
endif()

add_executable(h30_imu_bridge src/h30_imu_bridge_node.cpp)
target_compile_features(h30_imu_bridge PRIVATE cxx_std_17)
ament_target_dependencies(h30_imu_bridge PUBLIC
  rclcpp sensor_msgs std_msgs geometry_msgs)
target_link_libraries(h30_imu_bridge PRIVATE ${estimation_target} Eigen3::Eigen)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(h30_imu_bridge PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(TARGETS h30_imu_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rules DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/setup_udev.sh
  scripts/build_serial_arm64.sh
  scripts/check_h30_runtime.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME imu_bridge_contract
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_bridge_contract.py
      --package-root ${CMAKE_CURRENT_SOURCE_DIR}
  )
  set_tests_properties(imu_bridge_contract PROPERTIES TIMEOUT 30)
endif()

ament_package()
