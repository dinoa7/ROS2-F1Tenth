cmake_minimum_required(VERSION 3.8)
project(pure_pursuit_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

add_executable(pure_pursuit_cpp_exe src/pure_pursuit_node.cpp)
target_include_directories(pure_pursuit_cpp_exe PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(pure_pursuit_cpp_exe
  rclcpp nav_msgs visualization_msgs ackermann_msgs)

# Offline replay tool used by the parity test and the latency benchmark.
add_executable(pure_pursuit_replay src/pure_pursuit_replay.cpp)
target_include_directories(pure_pursuit_replay PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(pure_pursuit_replay ackermann_msgs)

install(TARGETS pure_pursuit_cpp_exe pure_pursuit_replay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pure_pursuit_core test/test_pure_pursuit_core.cpp)
  target_include_directories(test_pure_pursuit_core PRIVATE include)
endif()

ament_package()
