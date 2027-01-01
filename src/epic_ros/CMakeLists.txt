cmake_minimum_required(VERSION 3.16)
project(epic_ros)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_library(epic_ros INTERFACE)
target_include_directories(epic_ros INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(epic_ros INTERFACE rclcpp geometry_msgs tf2)

install(TARGETS epic_ros EXPORT export_epic_ros)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_epic_ros)
ament_export_dependencies(rclcpp geometry_msgs tf2)

ament_package()
