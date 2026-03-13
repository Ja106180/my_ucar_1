cmake_minimum_required(VERSION 2.8.3)
project(ucar_nav)

find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  roscpp
  rospy
  std_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(
  PROGRAMS
    scripts/auto_clear_costmap.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
