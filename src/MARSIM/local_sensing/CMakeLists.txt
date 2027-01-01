cmake_minimum_required(VERSION 3.16)
project(local_sensing_node)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(epic_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search features)

set(DEPS
  ament_index_cpp cv_bridge epic_ros geometry_msgs nav_msgs pcl_conversions
  sensor_msgs tf2_ros OpenCV PCL)

# LiDAR renderer that runs on the CPU. Needs no graphics card and no display.
add_executable(pcl_render_node
  src/pointcloud_render_node.cpp
  include/ikd-Tree/ikd_Tree.cpp
  include/FOV_Checker/FOV_Checker.cpp)
target_include_directories(pcl_render_node PRIVATE include)
ament_target_dependencies(pcl_render_node ${DEPS})
target_link_libraries(pcl_render_node Eigen3::Eigen OpenMP::OpenMP_CXX)
install(TARGETS pcl_render_node DESTINATION lib/${PROJECT_NAME})

# LiDAR renderer that uses OpenGL. Only built when GLFW is installed
# (sudo apt install libglfw3-dev); everything else works without it.
find_package(glfw3 QUIET)
if(glfw3_FOUND)
  add_library(glad STATIC include/glad.c)
  target_include_directories(glad PUBLIC include)
  target_link_libraries(glad PUBLIC ${CMAKE_DL_LIBS})

  add_executable(opengl_render_node
    src/opengl_render_node.cpp
    include/ikd-Tree/ikd_Tree.cpp
    include/FOV_Checker/FOV_Checker.cpp)
  target_include_directories(opengl_render_node PRIVATE include)
  ament_target_dependencies(opengl_render_node ${DEPS})
  target_link_libraries(opengl_render_node glad glfw Eigen3::Eigen OpenMP::OpenMP_CXX)
  install(TARGETS opengl_render_node DESTINATION lib/${PROJECT_NAME})
  install(FILES include/360camera.vs include/camera.fs
    DESTINATION share/${PROJECT_NAME}/shaders)
else()
  message(WARNING "GLFW not found: building without the GPU LiDAR renderer. "
    "Simulations will use the CPU renderer (use_gpu:=false).")
endif()

ament_package()
