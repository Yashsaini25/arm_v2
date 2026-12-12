cmake_minimum_required(VERSION 3.10)
project(arm_pick_place)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds launch materials
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/pick_and_place_node.py
    scripts/phase1_benchmark.py
    scripts/generate_workcell_mat.py
    scripts/scan_flat_workspace.py
    scripts/scan_option2_envelope.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
