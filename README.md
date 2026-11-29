# myCobot 280 — guayabas (robot real)

Espacio de trabajo ROS 2 Humble para detectar y agarrar guayabas con un myCobot 280 real.

## Paquetes
- `src/mycobot_280_real`: cámara web (`webcam_node.py`), detector Deformable DETR + PVTv2
  (`guava_detector_node.py`), servo visual (`acercar_guayaba_node.py`) y agarre
  (`agarrar_guayaba_node.py`).
- `src/mycobot_gripper`: nodo de la pinza MG996R (`/gripper/angle`) y firmware ESP32.
- `models_ia/guayabas/ckpt_pvt_v3/ckpt_pvt`: modelo de guayabas (Git LFS).
- `referencias_agarre/`: imágenes de referencia del agarre y notas.

## Uso
```bash
git lfs pull                      # descarga el modelo
colcon build --packages-select mycobot_280_real mycobot_gripper
source install/setup.bash
ros2 launch mycobot_280_real guava_detection.launch.py      # terminal 1
ros2 run mycobot_280_real agarrar_guayaba_node.py           # terminal 2 (python del sistema, con pymycobot)
```
