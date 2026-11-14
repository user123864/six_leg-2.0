cmake_minimum_required(VERSION 3.16)
project(hexapod_gait VERSION 0.1.0 LANGUAGES CXX)
find_package(ament_cmake QUIET)
find_package(Eigen3 REQUIRED)

add_library(hexapod_gait src/tripod_gait.cpp)
add_library(hexapod_gait::hexapod_gait ALIAS hexapod_gait)
set_target_properties(hexapod_gait PROPERTIES
  POSITION_INDEPENDENT_CODE ON WINDOWS_EXPORT_ALL_SYMBOLS ON)
target_compile_features(hexapod_gait PUBLIC cxx_std_17)
target_include_directories(hexapod_gait PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(hexapod_gait PUBLIC Eigen3::Eigen)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hexapod_gait PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(DIRECTORY include/ DESTINATION include)
install(TARGETS hexapod_gait EXPORT export_hexapod_gait
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_tripod_gait test/test_tripod_gait.cpp)
  target_link_libraries(test_tripod_gait PRIVATE hexapod_gait)
  add_test(NAME tripod_gait COMMAND test_tripod_gait)
  set_tests_properties(tripod_gait PROPERTIES TIMEOUT 30)
endif()
option(HEXAPOD_GAIT_BUILD_OFFLINE "Build model/safety/MuJoCo offline integration" OFF)
option(HEXAPOD_GAIT_BUILD_MODEL_CONTROL "Build shared model-based joint control" ${ament_cmake_FOUND})
if(HEXAPOD_GAIT_BUILD_OFFLINE OR HEXAPOD_GAIT_BUILD_MODEL_CONTROL)
  find_package(hexapod_model REQUIRED)
  find_package(hexapod_safety REQUIRED)
  find_package(nlohmann_json REQUIRED)
  add_library(joint_space_control SHARED src/joint_space_control.cpp)
  add_library(hexapod_gait::joint_space_control ALIAS joint_space_control)
  target_compile_features(joint_space_control PUBLIC cxx_std_17)
  target_link_libraries(joint_space_control PUBLIC hexapod_gait
    hexapod_model::hexapod_model hexapod_safety::hexapod_safety
    PRIVATE nlohmann_json::nlohmann_json)
  install(TARGETS joint_space_control EXPORT export_hexapod_gait
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(FILES config/offline_gains.json DESTINATION share/${PROJECT_NAME}/config)
endif()
if(HEXAPOD_GAIT_BUILD_OFFLINE)
  add_executable(gait_offline_bridge tools/gait_offline_bridge.cpp)
  target_link_libraries(gait_offline_bridge PRIVATE joint_space_control)
  install(TARGETS gait_offline_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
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
    add_test(NAME gait_mujoco
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/validate_mujoco.py
        --bridge $<TARGET_FILE:gait_offline_bridge>
        --description "${HEXAPOD_DESCRIPTION_DIR}")
    set_tests_properties(gait_mujoco PROPERTIES TIMEOUT 120)
    add_test(NAME offline_joint_gains
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_offline_gains.py
        --bridge $<TARGET_FILE:gait_offline_bridge>
        --description "${HEXAPOD_DESCRIPTION_DIR}")
    set_tests_properties(offline_joint_gains PROPERTIES TIMEOUT 120)
  endif()
  install(FILES tools/validate_mujoco.py tools/joint_gains.py
    DESTINATION share/${PROJECT_NAME}/tools)
  install(FILES config/offline_gains.json DESTINATION share/${PROJECT_NAME}/config)
endif()

if(ament_cmake_FOUND)
  ament_export_targets(export_hexapod_gait HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3)
  if(HEXAPOD_GAIT_BUILD_OFFLINE OR HEXAPOD_GAIT_BUILD_MODEL_CONTROL)
    ament_export_dependencies(hexapod_model hexapod_safety)
  endif()
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  configure_package_config_file(cmake/hexapod_gaitConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_gaitConfig.cmake"
    INSTALL_DESTINATION lib/cmake/hexapod_gait)
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_gaitConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/hexapod_gaitConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/hexapod_gaitConfigVersion.cmake"
    DESTINATION lib/cmake/hexapod_gait)
  install(EXPORT export_hexapod_gait NAMESPACE hexapod_gait::
    DESTINATION lib/cmake/hexapod_gait)
endif()
