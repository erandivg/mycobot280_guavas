"""Webcam a 640x480 + detector de guayabas (red PVT + Deformable DETR).

  ros2 launch mycobot_280_real guava_detection.launch.py [device:=0] [threshold:=0.5] [fp16:=true]

Los dos nodos corren con el python del venv (opencv, torch, transformers), no hace falta activarlo.

Tópicos ROS:
  /camera/image/compressed, /camera/camera_info          (webcam, JPEG)
  /guayabas/count, /guayabas/debug_image/compressed      (detector)
Ver las detecciones:  ros2 run rqt_image_view rqt_image_view /guayabas/debug_image/compressed
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_prefix


def espacio_de_trabajo():
    """Raíz del espacio de trabajo: la carpeta que contiene install/ y src/."""
    d = get_package_prefix('mycobot_280_real')      # <ws>/install/mycobot_280_real
    while d != os.path.dirname(d):
        if os.path.isdir(os.path.join(d, 'install')) and os.path.isdir(os.path.join(d, 'src')):
            return d
        d = os.path.dirname(d)
    return os.getcwd()


WS = espacio_de_trabajo()


def generate_launch_description():
    venv_python = [LaunchConfiguration('venv_python'), ' ']

    # El prefix usa el python del venv; los paquetes de ROS llegan por el PYTHONPATH ya sourceado.
    webcam = Node(
        package='mycobot_280_real', executable='webcam_node.py',
        output='screen',
        prefix=venv_python,
        parameters=[{'device': ParameterValue(LaunchConfiguration('device'), value_type=int),
                     'width': 640, 'height': 480}],
    )

    detector = Node(
        package='mycobot_280_real', executable='guava_detector_node.py',
        output='screen',
        prefix=venv_python,
        parameters=[{'model_path': LaunchConfiguration('model_path'),
                     'threshold': ParameterValue(LaunchConfiguration('threshold'), value_type=float),
                     'fp16': ParameterValue(LaunchConfiguration('fp16'), value_type=bool)}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='0', description='/dev/videoN de la webcam'),
        DeclareLaunchArgument('threshold', default_value='0.5'),
        DeclareLaunchArgument('fp16', default_value='false',
                              description='media precisión en GPU (algo más rápido)'),
        DeclareLaunchArgument('model_path',
                              default_value=os.path.join(WS, 'models_ia', 'guayabas', 'ckpt_pvt_v2', 'ckpt_pvt')),
        DeclareLaunchArgument('venv_python', default_value=os.path.join(WS, '.venv', 'bin', 'python3')),
        webcam,
        detector,
    ])
