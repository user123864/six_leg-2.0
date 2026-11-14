cmake_minimum_required(VERSION 3.16)
project(hexapod_model LANGUAGES CXX)

# Also allow standalone CMake builds for offline model/MuJoCo validation.
find_package(ament_cmake QUIET)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)

add_library(hexapod_model SHARED
  src/robot_model.cpp
  src/kinematics.cpp
  src/dynamics.cpp
)
add_library(hexapod_model::hexapod_model ALIAS hexapod_model)
set_target_properties(hexapod_model PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
target_compile_features(hexapod_model PUBLIC cxx_std_17)
target_include_directories(hexapod_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(hexapod_model PUBLIC Eigen3::Eigen PRIVATE pinocchio::pinocchio)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hexapod_model PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS hexapod_model EXPORT export_hexapod_model
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

include(CTest)
if(BUILD_TESTING)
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
  add_executable(test_robot_model test/test_robot_model.cpp)
  target_link_libraries(test_robot_model PRIVATE hexapod_model)
  add_test(NAME robot_model
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/run_model_test.py
      --description "${HEXAPOD_DESCRIPTION_DIR}"
      --executable $<TARGET_FILE:test_robot_model>
  )
  set_tests_properties(robot_model PROPERTIES TIMEOUT 30)
  option(HEXAPOD_MODEL_TEST_MUJOCO "Compare model results against MuJoCo" OFF)
  if(HEXAPOD_MODEL_TEST_MUJOCO)
    add_executable(model_snapshot test/model_snapshot.cpp)
    target_link_libraries(model_snapshot PRIVATE hexapod_model)
    add_test(NAME model_mujoco
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/run_model_test.py
        --description "${HEXAPOD_DESCRIPTION_DIR}"
        --executable $<TARGET_FILE:model_snapshot>
        --mujoco
    )
    set_tests_properties(model_mujoco PROPERTIES TIMEOUT 60)
  endif()
endif()

if(ament_cmake_FOUND)
  ament_export_targets(export_hexapod_model HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 pinocchio)
  ament_export_include_directories(include)
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  configure_package_config_file(cmake/hexapod_modelConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_modelConfig.cmake"
    INSTALL_DESTINATION lib/cmake/hexapod_model)
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_modelConfigVersion.cmake"
    VERSION 0.1.0 COMPATIBILITY SameMajorVersion)
  install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_modelConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_modelConfigVersion.cmake"
    DESTINATION lib/cmake/hexapod_model)
  install(EXPORT export_hexapod_model NAMESPACE hexapod_model::
    DESTINATION lib/cmake/hexapod_model)
endif()
