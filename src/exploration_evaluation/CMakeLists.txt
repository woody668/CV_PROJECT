cmake_minimum_required(VERSION 3.0.2)
project(exploration_evaluation)

find_package(catkin REQUIRED COMPONENTS rospy std_msgs)

catkin_package(CATKIN_DEPENDS rospy std_msgs)

catkin_install_python(PROGRAMS
  scripts/collect_metrics.py
  scripts/summarize_runs.py
  DESTINATION lib/exploration_evaluation
)