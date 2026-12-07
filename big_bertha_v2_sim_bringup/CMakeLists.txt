cmake_minimum_required(VERSION 3.8)
project(big_bertha_v2_sim_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch config assets
  DESTINATION share/${PROJECT_NAME})
# Isaac uses its own Python environment. Install the source alongside the
# configuration so the runner can be launched by that interpreter directly.
install(DIRECTORY ${PROJECT_NAME}
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)

ament_package()
