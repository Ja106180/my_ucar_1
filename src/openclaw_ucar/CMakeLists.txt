cmake_minimum_required(VERSION 3.0.2)
project(openclaw_ucar)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  std_srvs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/lidar_skill_server.py
  scripts/robot_beacon.py
  scripts/move_skill_server.py
  scripts/safe_move_server.py
  scripts/web_host.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
