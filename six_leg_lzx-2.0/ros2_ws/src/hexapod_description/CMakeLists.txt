cmake_minimum_required(VERSION 3.8)
project(hexapod_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes mujoco rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_program(XACRO_EXECUTABLE xacro REQUIRED)

  add_test(
    NAME description_contract
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/check_description_contract.py
      --xacro-executable ${XACRO_EXECUTABLE}
      --xacro ${CMAKE_CURRENT_SOURCE_DIR}/urdf/hexapod.urdf.xacro
      --mjcf ${CMAKE_CURRENT_SOURCE_DIR}/mujoco/hexapod_dynamic.xml
      --mesh-dir ${CMAKE_CURRENT_SOURCE_DIR}/meshes
  )
  set_tests_properties(description_contract PROPERTIES TIMEOUT 30)
endif()

ament_package()
