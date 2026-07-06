cmake_minimum_required(VERSION 3.8)
project(formation_cbf_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(formation_cbf_core REQUIRED)

add_executable(formation_cbf_node src/formation_cbf_node.cpp)
ament_target_dependencies(formation_cbf_node
  rclcpp geometry_msgs px4_msgs
)
target_link_libraries(formation_cbf_node formation_cbf_core::formation_cbf_core)

install(TARGETS formation_cbf_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
