"""Secuencia de agarres: rojo -> azul -> amarillo, soltando cada cubo en una casilla.

Con la simulación ya corriendo (gazebo.launch.py, que también lanza el detector):
  ros2 launch mycobot_280_cell pick_sequence.launch.py [sequence:=cubo_rojo,cubo_azul,cubo_amarillo]

Las casillas de colocación son el parámetro place_slots del ejecutor (grasp_executor_node.py).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('sequence', default_value='cubo_rojo,cubo_azul,cubo_amarillo',
                              description='cubos en orden, separados por comas'),
        DeclareLaunchArgument('max_attempts', default_value='3'),
        Node(package='mycobot_280_cell', executable='grasp_executor_node.py', output='screen',
             parameters=[sim, {'place': True}]),
        Node(package='mycobot_280_cell', executable='pick_sequence_node.py', output='screen',
             parameters=[sim, {'sequence': LaunchConfiguration('sequence'),
                               'max_attempts': LaunchConfiguration('max_attempts')}]),
    ])
