
cmake_minimum_required(VERSION 3.8)
project(obstacle_detection)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ROS2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(obstacle_interfaces REQUIRED)
find_package(pcl_conversions REQUIRED)

# Point Cloud Library
find_package(PCL REQUIRED COMPONENTS
  common
  filters
  segmentation
  search
  kdtree
  sample_consensus
)

# Create executable
add_executable(cluster_test
  src/cluster_test.cpp
)

# Link ROS2 dependencies
ament_target_dependencies(cluster_test
  rclcpp
  sensor_msgs
  geometry_msgs
  obstacle_interfaces
  pcl_conversions
)

# Link PCL
target_include_directories(cluster_test PRIVATE
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(cluster_test
  ${PCL_LIBRARIES}
)

# Install executable
install(TARGETS
  cluster_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
