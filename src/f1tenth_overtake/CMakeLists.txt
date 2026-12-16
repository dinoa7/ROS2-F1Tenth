cmake_minimum_required(VERSION 3.8)
project(f1tenth_overtake)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(f1tenth_raceline REQUIRED)

add_executable(overtake_node src/overtake_node.cpp)
target_include_directories(overtake_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(overtake_node
  rclcpp nav_msgs std_msgs ackermann_msgs f1tenth_raceline)

install(TARGETS overtake_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_overtake_planner test/test_overtake_planner.cpp)
  target_include_directories(test_overtake_planner PRIVATE include)
  ament_target_dependencies(test_overtake_planner f1tenth_raceline)
endif()

ament_package()
