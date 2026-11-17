cmake_minimum_required(VERSION 3.8)
project(gauge_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models rviz worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/worker_mover.py scripts/eval_interface.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/eval_logic.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
