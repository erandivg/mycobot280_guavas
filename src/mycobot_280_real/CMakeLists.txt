cmake_minimum_required(VERSION 3.8)
project(mycobot_280_real)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

# Nodos de Python. Necesitan opencv/torch/transformers del venv (~/Documents/cobot_ros2/.venv):
# el launch los corre con ese python; con ros2 run, activar antes el venv.
install(PROGRAMS
  scripts/webcam_node.py
  scripts/guava_detector_node.py
  scripts/pose_inicial_node.py
  scripts/acercar_guayaba_node.py
  scripts/agarrar_guayaba_node.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
