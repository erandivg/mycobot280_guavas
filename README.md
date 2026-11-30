# myCobot 280 — Guava Detection and Grasping (real robot)

ROS 2 Humble workspace for detecting and grasping guavas with a real myCobot 280.

![Guavas detected by the model from the gripper camera](image.png)

*Guavas detected by the Deformable DETR + PVTv2 model, seen from the camera mounted on the gripper.*

## Packages
- `src/mycobot_280_real`: webcam (`webcam_node.py`), Deformable DETR + PVTv2 detector
  (`guava_detector_node.py`), visual servoing (`acercar_guayaba_node.py`) and grasping
  (`agarrar_guayaba_node.py`).
- `src/mycobot_gripper`: MG996R gripper node (`/gripper/angle`) and ESP32 firmware.
- `models_ia/guayabas/ckpt_pvt_v2/ckpt_pvt`: guava detection model (Git LFS).
- `referencias_agarre/`: grasp reference images and notes.

## Setup
```bash
git lfs pull                      # download the model
colcon build --packages-select mycobot_280_real mycobot_gripper
```

**Python environment for the detector** (not included in the repo). The camera and detector
run inside a virtual environment (Python 3.10, the one used by ROS 2 Humble):
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install torch torchvision          # pick the CUDA build for your GPU at pytorch.org
pip install transformers timm safetensors opencv-python-headless pillow "numpy<2" \
            pyyaml catkin-pkg empy==3.3.4 lark   # the last four let rclpy/ros2 run inside the venv
deactivate
```

The arm and gripper nodes run with the system Python (no venv) and need:
```bash
pip install pymycobot pyserial
```

Ports: `/dev/ttyACM0` = myCobot, `/dev/ttyUSB0` = gripper. If the myCobot does not respond,
check the 12 V power supply and set the M5 screen to Transponder → USB UART ("Atom: ok").

## Usage
In every terminal:
```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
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
ros2 run mycobot_280_real agarrar_guayaba_node.py --ros-args -p solo_prueba:=true
# real grasp
ros2 run mycobot_280_real agarrar_guayaba_node.py
```
Ctrl+C stops the arm.

The final grasp alignment uses the reference images in `referencias_agarre/`
(`agarre_bueno_z88.jpg` is the target position; see `NOTAS.md`).
