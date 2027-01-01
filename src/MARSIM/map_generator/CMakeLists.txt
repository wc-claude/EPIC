cmake_minimum_required(VERSION 3.16)
project(map_generator)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(epic_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)

add_executable(map_pub
  src/map_publisher.cpp)
ament_target_dependencies(map_pub
  epic_ros
  pcl_conversions
  sensor_msgs
  PCL)

install(TARGETS map_pub
  DESTINATION lib/${PROJECT_NAME})

# The maps are large downloads that are not part of the repository. Record where
# they belong, so a map dropped into resource/ works without building again.
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/map_dir "${CMAKE_CURRENT_SOURCE_DIR}/resource")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/map_dir
  DESTINATION share/${PROJECT_NAME})

ament_package()
