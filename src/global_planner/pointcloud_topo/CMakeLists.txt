cmake_minimum_required(VERSION 3.16)
project(pointcloud_topo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lidar_map REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

add_library(parallel_bubble_astar SHARED
  src/parallel_bubble_astar.cpp)
target_include_directories(parallel_bubble_astar PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(parallel_bubble_astar PUBLIC
  epic_ros
  geometry_msgs
  lidar_map
  pcl_conversions
  visualization_msgs
  PCL)
target_link_libraries(parallel_bubble_astar PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)

add_library(pointcloud_topo SHARED
  src/topo_skeleton_graph.cpp
  src/historical_odom_graph.cpp
  src/bubble_split.cpp)
target_include_directories(pointcloud_topo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(pointcloud_topo PUBLIC
  epic_ros
  geometry_msgs
  lidar_map
  pcl_conversions
  visualization_msgs
  PCL)
target_link_libraries(pointcloud_topo PUBLIC parallel_bubble_astar Eigen3::Eigen OpenMP::OpenMP_CXX)

install(TARGETS parallel_bubble_astar pointcloud_topo
  EXPORT export_pointcloud_topo
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_pointcloud_topo HAS_LIBRARY_TARGET)
ament_export_dependencies(epic_ros geometry_msgs lidar_map pcl_conversions visualization_msgs PCL Eigen3 OpenMP)

ament_package()
