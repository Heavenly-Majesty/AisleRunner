cmake_minimum_required(VERSION 3.8)
project(amr_safety_guard)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(ENABLE_SANITIZERS "Enable ASan and UBSan" OFF)
if(ENABLE_SANITIZERS)
  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=address,undefined)
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(safety_guard_core STATIC
  src/safety_guard_core.cpp
)
target_include_directories(safety_guard_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(safety_guard_core PUBLIC cxx_std_17)

add_executable(safety_guard_node src/safety_guard_node.cpp)
target_compile_features(safety_guard_node PUBLIC cxx_std_17)
ament_target_dependencies(safety_guard_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
)
target_link_libraries(safety_guard_node safety_guard_core)

install(TARGETS safety_guard_core
  ARCHIVE DESTINATION lib
)
install(TARGETS safety_guard_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_guard_core test/test_safety_guard_core.cpp)
  if(TARGET test_safety_guard_core)
    target_link_libraries(test_safety_guard_core safety_guard_core)
  endif()
endif()

ament_package()
