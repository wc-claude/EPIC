cmake_minimum_required(VERSION 3.16)
project(path_searching)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(lidar_map REQUIRED)
find_package(pointcloud_topo REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)
find_package(Eigen3 REQUIRED)

add_library(path_searching SHARED
  src/bubble_astar.cpp)
target_include_directories(path_searching PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(path_searching PUBLIC
  epic_ros
  lidar_map
  pointcloud_topo
  visualization_msgs
  PCL)
target_link_libraries(path_searching PUBLIC Eigen3::Eigen)

install(TARGETS path_searching
  EXPORT export_path_searching
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_path_searching HAS_LIBRARY_TARGET)
ament_export_dependencies(epic_ros lidar_map pointcloud_topo visualization_msgs PCL Eigen3)

ament_package()
