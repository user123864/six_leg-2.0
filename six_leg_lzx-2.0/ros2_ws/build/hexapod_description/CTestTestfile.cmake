# CMake generated Testfile for 
# Source directory: /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description
# Build directory: /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/build/hexapod_description
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(description_contract "/usr/bin/python3" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description/test/check_description_contract.py" "--xacro-executable" "/opt/ros/humble/bin/xacro" "--xacro" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description/urdf/hexapod.urdf.xacro" "--mjcf" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description/mujoco/hexapod_dynamic.xml" "--mesh-dir" "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description/meshes")
set_tests_properties(description_contract PROPERTIES  TIMEOUT "30" _BACKTRACE_TRIPLES "/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description/CMakeLists.txt;15;add_test;/mnt/hgfs/six_leg_lzx-2.0/ros2_ws/src/hexapod_description/CMakeLists.txt;0;")
