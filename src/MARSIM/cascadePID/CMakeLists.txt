cmake_minimum_required(VERSION 3.16)
project(cascade_pid)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(epic_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(cascade_pid_node
  src/cascadePID_node.cpp)
target_include_directories(cascade_pid_node PRIVATE include)
ament_target_dependencies(cascade_pid_node
  ament_index_cpp
  epic_ros
  geometry_msgs
  nav_msgs
  quadrotor_msgs
  std_msgs)
target_link_libraries(cascade_pid_node Eigen3::Eigen)

install(TARGETS cascade_pid_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
