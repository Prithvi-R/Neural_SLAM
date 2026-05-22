cmake_minimum_required(VERSION 3.8)
project(pseudo_rgbd_slam)

# Enforce C++14 or C++17 (required for Eigen and modern ORB-SLAM2 builds)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native")

# Find ROS2 dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Find OpenCV
find_package(OpenCV REQUIRED)
add_definitions(-DOPENCV4)

# Find Eigen3
find_package(Eigen3 REQUIRED)

# Define Workspace paths for local dependencies dynamically relative to this package directory
get_filename_component(WORKSPACE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(PANGOLIN_DIR "${WORKSPACE_DIR}/deps/Pangolin")
set(ORB_SLAM2_DIR "${WORKSPACE_DIR}/deps/ORB_SLAM2")

# Include directories
include_directories(
  include
  ${Eigen3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PANGOLIN_DIR}/include
  ${PANGOLIN_DIR}/build/src/include
  ${ORB_SLAM2_DIR}
  ${ORB_SLAM2_DIR}/include
  ${ORB_SLAM2_DIR}/Thirdparty/g2o
  ${ORB_SLAM2_DIR}/Thirdparty/DBoW2
)

# Define libraries to link
set(PANGOLIN_LIBRARY "${PANGOLIN_DIR}/build/src/libpangolin.so")
set(ORB_SLAM2_LIBRARY "${ORB_SLAM2_DIR}/lib/libORB_SLAM2.so")
set(DBOW2_LIBRARY "${ORB_SLAM2_DIR}/Thirdparty/DBoW2/lib/libDBoW2.so")
set(G2O_LIBRARY "${ORB_SLAM2_DIR}/Thirdparty/g2o/lib/libg2o.so")

# C++ Executable: pseudo_slam_node
add_executable(pseudo_slam_node src/pseudo_slam_node.cpp)
target_link_libraries(pseudo_slam_node
  ${ORB_SLAM2_LIBRARY}
  ${DBOW2_LIBRARY}
  ${G2O_LIBRARY}
  ${PANGOLIN_LIBRARY}
  ${OpenCV_LIBRARIES}
  GL
  GLU
  GLEW
  X11
)
ament_target_dependencies(pseudo_slam_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  cv_bridge
  message_filters
  image_transport
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install C++ executables
install(TARGETS
  pseudo_slam_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  pseudo_rgbd_slam/image_broadcaster_node.py
  pseudo_rgbd_slam/depth_estimator_node.py
  pseudo_rgbd_slam/viewer_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install configuration and launch files
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
