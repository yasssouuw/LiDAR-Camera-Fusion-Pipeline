cmake_minimum_required(VERSION 3.8)
project(lidar_camera_fusion)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation search kdtree)
find_package(OpenCV REQUIRED)

add_executable(fusion_node src/fusion_node.cpp)
ament_target_dependencies(fusion_node
  rclcpp sensor_msgs geometry_msgs visualization_msgs
  tf2_ros tf2_sensor_msgs tf2_geometry_msgs
  cv_bridge message_filters pcl_ros pcl_conversions)
target_link_libraries(fusion_node ${PCL_LIBRARIES} ${OpenCV_LIBS})
target_include_directories(fusion_node PUBLIC
  ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

install(TARGETS fusion_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
