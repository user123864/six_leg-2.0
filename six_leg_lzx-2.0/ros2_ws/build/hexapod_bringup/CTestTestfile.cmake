# CMake generated Testfile for 
# Source directory: /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_bringup
# Build directory: /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_bringup
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(bringup_contract "/usr/bin/python3" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_bringup/test/check_bringup_contract.py" "--controllers" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_bringup/config/controllers.yaml" "--launch" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_bringup/launch/control.launch.py")
set_tests_properties(bringup_contract PROPERTIES  TIMEOUT "30" _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_bringup/CMakeLists.txt;13;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_bringup/CMakeLists.txt;0;")
