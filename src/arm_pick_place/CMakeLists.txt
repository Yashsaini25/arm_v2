cmake_minimum_required(VERSION 3.10)
project(arm_pick_place)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/pick_and_place_node.py
    scripts/phase1_benchmark.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
