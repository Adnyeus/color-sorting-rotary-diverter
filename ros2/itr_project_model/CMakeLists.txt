cmake_minimum_required(VERSION 3.10)
project(itr_project_model)

find_package(ament_cmake REQUIRED)

install(
DIRECTORY urdf meshes launch config worlds
DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/sweep_sequence.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
