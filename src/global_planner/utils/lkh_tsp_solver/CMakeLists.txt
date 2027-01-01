cmake_minimum_required(VERSION 3.16)
project(lkh_tsp_solver C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)

file(GLOB SRCS src/*.c)
add_library(lkh_tsp_solver SHARED ${SRCS} src/lkh_interface.cpp)
target_include_directories(lkh_tsp_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
# LKH.h defines its global variables in the header. That only links if C files
# may share them, which GCC stopped allowing by default in version 10.
target_compile_options(lkh_tsp_solver PRIVATE $<$<COMPILE_LANGUAGE:C>:-fcommon>)
target_link_libraries(lkh_tsp_solver PUBLIC m)

install(TARGETS lkh_tsp_solver
  EXPORT export_lkh_tsp_solver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_lkh_tsp_solver HAS_LIBRARY_TARGET)

ament_package()
