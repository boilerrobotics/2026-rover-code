
cmake_minimum_required(VERSION 3.8)
project(obstacle_interfaces)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)

# Generate custom message header
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObstacleLocations.msg"
  DEPENDENCIES geometry_msgs
)

# Create C++ executable
add_executable(cluster_test src/cluster_test.cpp)

ament_target_dependencies(cluster_test
  rclcpp
  sensor_msgs
  geometry_msgs
  pcl_conversions
)

# Link PCL
target_include_directories(cluster_test PRIVATE
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(cluster_test
  ${PCL_LIBRARIES}
)

# Link generated custom message
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME}
  rosidl_typesupport_cpp
)

target_link_libraries(cluster_test
  "${cpp_typesupport_target}"
)

# Install executable
install(TARGETS cluster_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
