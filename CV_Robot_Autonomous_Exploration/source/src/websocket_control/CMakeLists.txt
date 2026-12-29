cmake_minimum_required(VERSION 3.0.2)
project(websocket_control)
find_package(catkin REQUIRED COMPONENTS rospy nav_msgs robot_control)

catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy nav_msgs robot_control)
catkin_install_python(PROGRAMS
  scripts/chassis_sim.py
  scripts/chassis_client.py
  scripts/inspect_chassis.py
  scripts/websocket_server.py
  scripts/teleop_client.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_install_python(PROGRAMS test/test_teleop.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(test/teleop.test)
endif()
