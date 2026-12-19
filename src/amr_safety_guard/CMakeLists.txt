cmake_minimum_required(VERSION 3.8)
project(amr_safety_guard)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(safety_guard_node src/safety_guard_node.cpp)
target_compile_features(safety_guard_node PUBLIC cxx_std_17)
ament_target_dependencies(safety_guard_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
)

install(TARGETS safety_guard_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
