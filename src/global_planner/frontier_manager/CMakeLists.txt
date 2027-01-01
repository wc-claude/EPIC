cmake_minimum_required(VERSION 3.16)
project(frontier_manager)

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
find_package(pointcloud_topo REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

add_library(frontier_manager SHARED
  src/frontier_manager.cpp
  src/global_planning.cpp
  src/raycast.cpp
  src/frontier_viszer.cpp)
target_include_directories(frontier_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(frontier_manager PUBLIC
  epic_ros
  geometry_msgs
  lidar_map
  pcl_conversions
  pointcloud_topo
  sensor_msgs
  std_msgs
  visualization_msgs
  OpenCV
  PCL)
target_link_libraries(frontier_manager PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)

install(TARGETS frontier_manager
  EXPORT export_frontier_manager
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_frontier_manager HAS_LIBRARY_TARGET)
ament_export_dependencies(epic_ros geometry_msgs lidar_map pcl_conversions pointcloud_topo sensor_msgs std_msgs visualization_msgs OpenCV PCL Eigen3 OpenMP)

ament_package()
