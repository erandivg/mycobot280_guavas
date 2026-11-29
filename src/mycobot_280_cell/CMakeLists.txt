cmake_minimum_required(VERSION 3.8)
project(mycobot_280_cell)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf worlds config launch models
  DESTINATION share/${PROJECT_NAME})

# Nodos de Python. El detector necesita torch/transformers: correrlo con el venv activo
# (~/Documents/cobot_ros2/.venv). Los módulos (sin main) van junto a los nodos que los importan.
install(PROGRAMS
  scripts/arm_trajectory_controller.py
  scripts/gripper_mimic.py
  scripts/cube_detector_node.py
  scripts/visual_servo_node.py
  scripts/grasp_executor_node.py
  scripts/pick_sequence_node.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES
  scripts/cube_geometry.py
  scripts/ibvs.py
  scripts/mycobot_kin.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
