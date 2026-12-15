cmake_minimum_required(VERSION 3.8)
project(f1tenth_raceline)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

# Python: map -> centerline -> minimum-curvature line -> speed profile.
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/generate_raceline DESTINATION lib/${PROJECT_NAME})

# C++: the node that drives the line.
add_executable(raceline_follower_node src/raceline_follower_node.cpp)
target_include_directories(raceline_follower_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(raceline_follower_node rclcpp nav_msgs ackermann_msgs)

install(TARGETS raceline_follower_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_raceline_tracker test/test_raceline_tracker.cpp)
  target_include_directories(test_raceline_tracker PRIVATE include)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(raceline_python test/test_raceline.py TIMEOUT 300)
endif()

ament_export_include_directories(include)
ament_package()
