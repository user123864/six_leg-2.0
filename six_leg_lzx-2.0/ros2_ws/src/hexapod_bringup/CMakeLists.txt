cmake_minimum_required(VERSION 3.8)
project(hexapod_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME bringup_contract
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/check_bringup_contract.py
      --controllers ${CMAKE_CURRENT_SOURCE_DIR}/config/controllers.yaml
      --launch ${CMAKE_CURRENT_SOURCE_DIR}/launch/control.launch.py
  )
  set_tests_properties(bringup_contract PROPERTIES TIMEOUT 30)
endif()

ament_package()
