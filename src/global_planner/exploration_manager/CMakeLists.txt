cmake_minimum_required(VERSION 3.16)
project(epic_planner)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(frontier_manager REQUIRED)
find_package(lkh_tsp_solver REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(plan_manage REQUIRED)
find_package(pointcloud_topo REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

add_library(epic_planner SHARED
  src/fast_exploration_manager.cpp)
target_include_directories(epic_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(epic_planner PUBLIC
  epic_ros
  frontier_manager
  lkh_tsp_solver
  message_filters
  nav_msgs
  path_searching
  plan_manage
  pointcloud_topo
  quadrotor_msgs
  sensor_msgs
  std_msgs
  traj_utils
  visualization_msgs)
target_link_libraries(epic_planner PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)

add_executable(exploration_node
  src/exploration_node.cpp
  src/fast_exploration_fsm.cpp
  src/fsm_utils.cpp)
target_include_directories(exploration_node PRIVATE include)
ament_target_dependencies(exploration_node
  epic_ros
  frontier_manager
  lkh_tsp_solver
  message_filters
  nav_msgs
  path_searching
  plan_manage
  pointcloud_topo
  quadrotor_msgs
  sensor_msgs
  std_msgs
  traj_utils
  visualization_msgs)
target_link_libraries(exploration_node epic_planner Eigen3::Eigen OpenMP::OpenMP_CXX)

install(TARGETS epic_planner
  EXPORT export_epic_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS exploration_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.rviz" EXCLUDE)

ament_export_targets(export_epic_planner HAS_LIBRARY_TARGET)
ament_export_dependencies(epic_ros frontier_manager lkh_tsp_solver message_filters nav_msgs path_searching plan_manage pointcloud_topo quadrotor_msgs sensor_msgs std_msgs traj_utils visualization_msgs Eigen3 OpenMP)

ament_package()
