# CMake generated Testfile for 
# Source directory: /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can
# Build directory: /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_can
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(motor_can_converter "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_can/test_motor_can_converter")
set_tests_properties(motor_can_converter PROPERTIES  _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;128;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;0;")
add_test(motor_bus_config "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_can/test_motor_bus_config" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/config/motors.yaml")
set_tests_properties(motor_bus_config PROPERTIES  _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;134;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;0;")
add_test(socket_can_interface "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_can/test_socket_can_interface")
set_tests_properties(socket_can_interface PROPERTIES  _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;145;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;0;")
add_test(dual_can_motor_manager "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_can/test_dual_can_motor_manager" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/config/motors.yaml")
set_tests_properties(dual_can_motor_manager PROPERTIES  _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;153;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;0;")
add_test(motor_mapping "/usr/bin/python3" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/test/test_motor_mapping.py" "--config" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/config/motors.yaml")
set_tests_properties(motor_mapping PROPERTIES  _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;161;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_can/CMakeLists.txt;0;")
