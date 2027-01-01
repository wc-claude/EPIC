cmake_minimum_required(VERSION 3.16)
project(odom_visualization)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pose_utils REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Armadillo REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(odom_visualization
  src/odom_visualization.cpp)
ament_target_dependencies(odom_visualization
  epic_ros
  geometry_msgs
  message_filters
  nav_msgs
  pose_utils
  quadrotor_msgs
  sensor_msgs
  std_msgs
  tf2_ros
  visualization_msgs)
target_link_libraries(odom_visualization Eigen3::Eigen ${ARMADILLO_LIBRARIES})

install(TARGETS odom_visualization
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME})

ament_package()
