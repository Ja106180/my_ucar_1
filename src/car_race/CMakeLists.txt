cmake_minimum_required(VERSION 3.0.2)
project(car_race)

## Compile as C++11, supported in ROS Kinetic and newer
SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++0x")  

# set(OpenCV_DIR /usr/local/lib/cmake/opencv4)
find_package(OpenCV  REQUIRED)
find_package(Eigen3 REQUIRED)
set(Eigen3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf
)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES car_race
#  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp rospy sensor_msgs std_msgs std_srvs tf
#  DEPENDS system_lib
)


include_directories(
  include 
  src
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS} 
  ${OpenCV_INCLUDE_DIRS}
)

# # car_race
add_executable(car_race src/car_race.cpp)
target_link_libraries(car_race ${catkin_LIBRARIES})#
# # approach_server
add_executable(approach_server src/approach_server.cpp)
target_link_libraries(approach_server ${OpenCV_LIBS} ${catkin_LIBRARIES})# ${Boost_LIBRARIES}
