cmake_minimum_required(VERSION 3.8)
project(f1tenth_rl)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/ppo_driver_node
  scripts/train_ppo
  scripts/evaluate_ppo
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(rl_python test/test_rl.py TIMEOUT 300)
endif()

ament_package()
