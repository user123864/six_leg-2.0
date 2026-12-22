cmake_minimum_required(VERSION 3.8)
project(hexapod_bringup)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/bench_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/bench_core.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/estop_node.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/estop_core.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/software_estop_node.py scripts/software_estop_cli.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/software_estop_core.py DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME bench_session COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_bench_session.py)
  add_test(NAME estop_input COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_estop_core.py)
  add_test(NAME software_estop COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_software_estop.py)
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
