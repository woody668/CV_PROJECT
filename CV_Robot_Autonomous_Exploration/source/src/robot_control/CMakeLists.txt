cmake_minimum_required(VERSION 3.0.2)
project(robot_control)
find_package(catkin REQUIRED COMPONENTS rospy sensor_msgs nav_msgs geometry_msgs message_generation)

add_message_files(FILES ManualInput.msg)
add_service_files(FILES Control.srv)
generate_messages()

catkin_package(CATKIN_DEPENDS rospy sensor_msgs nav_msgs geometry_msgs message_runtime)
catkin_install_python(PROGRAMS scripts/manual_control.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
