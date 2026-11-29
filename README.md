# myCobot 280 — Guava Detection and Grasping (real robot)

ROS 2 Humble workspace for detecting and grasping guavas with a real myCobot 280.

![Guavas detected by the model from the gripper camera](image.png)

*Guavas detected by the Deformable DETR + PVTv2 model, seen from the camera mounted on the gripper.*

## Packages
- `src/mycobot_280_real`: webcam (`webcam_node.py`), Deformable DETR + PVTv2 detector
  (`guava_detector_node.py`), visual servoing (`acercar_guayaba_node.py`) and grasping
  (`agarrar_guayaba_node.py`).
- `src/mycobot_gripper`: MG996R gripper node (`/gripper/angle`) and ESP32 firmware.
- `models_ia/guayabas/ckpt_pvt_v3/ckpt_pvt`: guava detection model (Git LFS).
- `referencias_agarre/`: grasp reference images and notes.

## Setup
```bash
git lfs pull                      # download the model
colcon build --packages-select mycobot_280_real mycobot_gripper
```

Ports: `/dev/ttyACM0` = myCobot, `/dev/ttyUSB0` = gripper. If the myCobot does not respond,
check the 12 V power supply and set the M5 screen to Transponder → USB UART ("Atom: ok").

## Usage
In every terminal:
```bash
cd ~/Documents/cobot_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash
```

**Terminal 1 — camera + detector** (with the venv):
```bash
source .venv/bin/activate
ros2 launch mycobot_280_real guava_detection.launch.py      # other camera: device:=2
```

**Terminal 2 — gripper** (without the venv):
```bash
ros2 launch mycobot_gripper gripper.launch.py
```

**Terminal 3 — grasp** (without the venv):
```bash
# dry run: moves down but does NOT close the gripper
ros2 run mycobot_280_real agarrar_guayaba_node.py --ros-args -p solo_prueba:=true -p diametro_mm:=50.0
# real grasp
ros2 run mycobot_280_real agarrar_guayaba_node.py --ros-args -p diametro_mm:=50.0
```
Ctrl+C stops the arm.

### Parameters (`-p name:=value`)
| Parameter | Description |
|---|---|
| `diametro_mm` | Guava diameter, measured with a ruler |
| `ajuste_z_mm` | Grasp height offset: `+10` = 1 cm higher, `-10` = lower (base: 98 mm) |
| `apriete_mm` | Grip squeeze, default 4; drops it → 6, bruises it → 2 |
| `tolerancia_agarre_px` | Default 20; if it says "no cierro" → 30 |
