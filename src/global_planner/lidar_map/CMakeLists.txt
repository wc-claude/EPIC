cmake_minimum_required(VERSION 3.16)
project(lidar_map)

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
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

add_library(ikd_tree SHARED
  src/ikd_Tree.cpp)
target_include_directories(ikd_tree PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ikd_tree PUBLIC
  epic_ros
  geometry_msgs
  message_filters
  nav_msgs
  pcl_conversions
  sensor_msgs
  std_msgs
  visualization_msgs
  OpenCV
  PCL)
target_link_libraries(ikd_tree PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)

add_library(unit_shpere SHARED
  src/sim_lio.cpp
  src/lidar_map_interface.cpp)
target_include_directories(unit_shpere PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(unit_shpere PUBLIC
  epic_ros
  geometry_msgs
  message_filters
  nav_msgs
  pcl_conversions
  sensor_msgs
  std_msgs
  visualization_msgs
  OpenCV
  PCL)
target_link_libraries(unit_shpere PUBLIC ikd_tree Eigen3::Eigen OpenMP::OpenMP_CXX)

install(TARGETS ikd_tree unit_shpere
  EXPORT export_lidar_map
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_lidar_map HAS_LIBRARY_TARGET)
ament_export_dependencies(epic_ros geometry_msgs message_filters nav_msgs pcl_conversions sensor_msgs std_msgs visualization_msgs OpenCV PCL Eigen3 OpenMP)

ament_package()
