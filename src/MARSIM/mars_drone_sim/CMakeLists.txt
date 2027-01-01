cmake_minimum_required(VERSION 3.16)
project(mars_drone_sim)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(quadrotor_dynamics_node
  src/quadrotor_dynamics_node.cpp)
target_include_directories(quadrotor_dynamics_node PRIVATE include)
ament_target_dependencies(quadrotor_dynamics_node
  epic_ros
  nav_msgs
  sensor_msgs
  std_msgs)
target_link_libraries(quadrotor_dynamics_node Eigen3::Eigen)

install(TARGETS quadrotor_dynamics_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
