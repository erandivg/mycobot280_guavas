"""Pipeline de agarre: servo visual + ejecutor de agarre (con la simulación ya corriendo).

El detector ya arranca con gazebo.launch.py, así que aquí no hace falta el venv:
  ros2 launch mycobot_280_cell gazebo.launch.py          # terminal 1
  ros2 launch mycobot_280_cell pick.launch.py target:=cubo_rojo   # terminal 2

Para otro intento basta con relanzar el servo (el detector y el ejecutor siguen activos):
  ros2 run mycobot_280_cell visual_servo_node.py --ros-args -p use_sim_time:=true -p target:=cubo_azul
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    target = LaunchConfiguration('target')
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='cubo_amarillo',
                              description='cubo_rojo | cubo_azul | cubo_amarillo'),
        Node(package='mycobot_280_cell', executable='grasp_executor_node.py', output='screen',
             parameters=[sim]),
        Node(package='mycobot_280_cell', executable='visual_servo_node.py', output='screen',
             parameters=[sim, {'target': target}]),
    ])
