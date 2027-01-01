cmake_minimum_required(VERSION 3.16)
project(waypoint_generator)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(waypoint_generator
  src/waypoint_generator.cpp)
ament_target_dependencies(waypoint_generator
  epic_ros
  geometry_msgs
  nav_msgs)
target_link_libraries(waypoint_generator Eigen3::Eigen)

install(TARGETS waypoint_generator
  DESTINATION lib/${PROJECT_NAME})

ament_package()
