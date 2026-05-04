cmake_minimum_required(VERSION 3.0.2)
project(aubo_vision)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  tf2_ros
)

find_package(k4a REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(aubo_k4a_cloud src/aubo_k4a_cloud.cpp)
target_link_libraries(aubo_k4a_cloud ${catkin_LIBRARIES} k4a::k4a)

add_executable(aubo_tf_bridge src/aubo_tf_bridge.cpp)
target_link_libraries(aubo_tf_bridge ${catkin_LIBRARIES})

add_executable(aubo_static_tf src/aubo_static_tf.cpp)
target_link_libraries(aubo_static_tf ${catkin_LIBRARIES})

add_executable(aubo_joint_state_bridge src/aubo_joint_state_bridge.cpp)
target_link_libraries(aubo_joint_state_bridge ${catkin_LIBRARIES})
