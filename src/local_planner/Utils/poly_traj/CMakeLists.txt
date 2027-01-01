cmake_minimum_required(VERSION 3.16)
project(poly_traj)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(poly_traj SHARED
  src/polynomial_traj.cpp)
target_include_directories(poly_traj PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(poly_traj PUBLIC Eigen3::Eigen)

install(TARGETS poly_traj
  EXPORT export_poly_traj
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_poly_traj HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

ament_package()
