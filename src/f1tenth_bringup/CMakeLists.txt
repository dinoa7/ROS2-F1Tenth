cmake_minimum_required(VERSION 3.8)
project(f1tenth_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/sim_monitor
  scripts/record_waypoints
  scripts/pure_pursuit_benchmark
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(pure_pursuit_parity test/test_pure_pursuit_parity.py TIMEOUT 120)
  # Real-time simulator runs: seven scenarios, up to a few minutes in total.
  ament_add_pytest_test(sim_closed_loop test/test_sim_closed_loop.py TIMEOUT 900)
  # Two flying laps of Spielberg on each of two lines, about four minutes.
  ament_add_pytest_test(sim_raceline test/test_sim_raceline.py TIMEOUT 600)
  # Two laps of Spielberg with the PPO driver through ROS, about two minutes.
  ament_add_pytest_test(sim_ppo test/test_sim_ppo.py TIMEOUT 400)
  # Two cars: an overtake, and a control run that ends in contact.
  ament_add_pytest_test(sim_overtake test/test_sim_overtake.py TIMEOUT 400)
endif()

ament_package()
