cmake_minimum_required(VERSION 2.8.3)
project(robotcraft_maze)

# Enable C++17 for structured bindings
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF) # Use -std=c++17 instead of -std=gnu++17

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  stage_ros
  std_msgs
  tf
  roslib
)

catkin_package()

find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}
)

add_executable(wpa_maze_solver src/maze_PRO_solver.cpp)
target_link_libraries(wpa_maze_solver
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)


add_executable(maze_BASIC_solver src/maze_BASIC_solver.cpp)
target_link_libraries(maze_BASIC_solver ${catkin_LIBRARIES})

add_executable(robot_mover src/robot_mover.cpp)
target_link_libraries(robot_mover ${catkin_LIBRARIES})

add_executable(robot_driver1 src/robot_driver1.cpp)
target_link_libraries(robot_driver1
  ${catkin_LIBRARIES}
)

