cmake_minimum_required(VERSION 3.16)
project(plan_manage)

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
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pointcloud_topo REQUIRED)
find_package(poly_traj REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)
find_package(Eigen3 REQUIRED)

add_library(plan_manage SHARED
  src/planner_manager.cpp)
target_include_directories(plan_manage PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(plan_manage PUBLIC
  epic_ros
  geometry_msgs
  lidar_map
  nav_msgs
  path_searching
  pcl_conversions
  pointcloud_topo
  poly_traj
  quadrotor_msgs
  sensor_msgs
  std_msgs
  traj_utils
  visualization_msgs
  PCL)
target_link_libraries(plan_manage PUBLIC Eigen3::Eigen)

add_executable(traj_server
  src/traj_server.cpp)
target_include_directories(traj_server PRIVATE include)
ament_target_dependencies(traj_server
  epic_ros
  geometry_msgs
  lidar_map
  nav_msgs
  path_searching
  pcl_conversions
  pointcloud_topo
  poly_traj
  quadrotor_msgs
  sensor_msgs
  std_msgs
  traj_utils
  visualization_msgs
  PCL)
target_link_libraries(traj_server Eigen3::Eigen)

install(TARGETS plan_manage
  EXPORT export_plan_manage
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS traj_server
  DESTINATION lib/${PROJECT_NAME})
install(FILES config/traj.rviz
  DESTINATION share/${PROJECT_NAME}/config)

ament_export_targets(export_plan_manage HAS_LIBRARY_TARGET)
ament_export_dependencies(epic_ros geometry_msgs lidar_map nav_msgs path_searching pcl_conversions pointcloud_topo poly_traj quadrotor_msgs sensor_msgs std_msgs traj_utils visualization_msgs PCL Eigen3)

ament_package()
