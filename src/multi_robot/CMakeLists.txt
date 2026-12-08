cmake_minimum_required(VERSION 3.0.2)
project(multi_robot)
find_package(catkin REQUIRED COMPONENTS roscpp gazebo_msgs geometry_msgs nav_msgs sensor_msgs tf2_ros)
catkin_python_setup()
catkin_package()
include_directories(${catkin_INCLUDE_DIRS})
add_executable(ade_v1_bridge src/ade_v1_bridge.cpp)
target_link_libraries(ade_v1_bridge ${catkin_LIBRARIES})
catkin_install_python(PROGRAMS
  scripts/sensor_description.py
  scripts/team_exploration.py
  scripts/verify_m1.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS ade_v1_bridge RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch rviz config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
