cmake_minimum_required(VERSION 3.0.2)
project(pointcloud_object_tracker)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)
add_compile_options(-std=c++14)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -w -g -fPIC")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  # message_generation
  message_filters
  quadrotor_msgs
  pcl_ros
)

catkin_package(
  CATKIN_DEPENDS roscpp 
  # message_runtime
  std_msgs pcl_ros message_filters quadrotor_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME}_node 
  src/pointcloud_object_tracker_node.cpp
  src/pointcloud_object_tracker.cpp
  src/EKF.cpp
  )

target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
)
add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})