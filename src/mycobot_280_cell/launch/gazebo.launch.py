"""Celda del myCobot 280 en Gazebo Harmonic: mesa, cubos, brazo + gripper + cámara RGB-D.

  ros2 launch mycobot_280_cell gazebo.launch.py [gazebo_gui:=true] [launch_detector:=true] [launch_rviz:=false]

El detector corre con el python del venv (torch/transformers), no hace falta activarlo.

Tópicos ROS:
  /camera/image, /camera/depth_image, /camera/camera_info, /camera/points   (Gazebo -> ROS)
  /joint_states                                                             (Gazebo -> ROS)
  /mycobot/<joint>/cmd_pos   std_msgs/Float64, rad, un tópico por articulación del brazo
  /mycobot/gripper/cmd_pos   std_msgs/Float64, rad de gripper_controller (0 abierto ... -0.74)
  /arm_group_controller/joint_trajectory          trajectory_msgs/JointTrajectory
  /arm_group_controller/follow_joint_trajectory   control_msgs/FollowJointTrajectory (acción)
  /cubos/<clase>/pose, /cubos/<clase>/pose_cam, /cubos/debug_image          (detector)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

GRIP_FOLLOWERS = ['gripper_base_to_gripper_right3',
                  'gripper_base_to_gripper_left2', 'gripper_left3_to_gripper_left1',
                  'gripper_base_to_gripper_right2', 'gripper_right3_to_gripper_right1']
ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']
TABLE_Z = '0.351'  # cubierta de la mesa en worlds/cell.sdf (el robot va encima)
WS = os.path.expanduser('~/Documents/cobot_ros2')


def generate_launch_description():
    pkg = get_package_share_directory('mycobot_280_cell')
    desc_share = get_package_share_directory('mycobot_description')
    xacro_file = os.path.join(pkg, 'urdf', 'mycobot_280_gripper_camera.urdf.xacro')

    world = LaunchConfiguration('world')
    launch_rviz = LaunchConfiguration('launch_rviz')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    launch_detector = LaunchConfiguration('launch_detector')

    # Gazebo resuelve package://mycobot_description/... y model://table buscando en GZ_SIM_RESOURCE_PATH
    resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share))
    models = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models'))

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=true base_z:=', TABLE_Z]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            # -r: arranca corriendo; -s: solo servidor (sin ventana) si gazebo_gui:=false
            'gz_args': [PythonExpression(["'-r -v 2 ' + ('' if '", gazebo_gui, "' == 'true' else '-s ')"]),
                        world],
        }.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'mycobot'],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='cell_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Cámara RGB-D (Gazebo -> ROS)
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            # Estado de todas las articulaciones (Gazebo -> ROS)
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            # Comandos (ROS -> Gazebo)
            '/mycobot/gripper/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        ] + [f'/mycobot/{j}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double' for j in ARM_JOINTS]
          + [f'/mycobot/gripper/{j}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double' for j in GRIP_FOLLOWERS],
    )

    # Los demás joints del gripper imitan a gripper_controller (dartsim no tiene mimic)
    gripper_mimic = Node(
        package='mycobot_280_cell', executable='gripper_mimic.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # Interpola trayectorias y alimenta los /mycobot/<joint>/cmd_pos (sustituye al JTC)
    arm_controller = Node(
        package='mycobot_280_cell', executable='arm_trajectory_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # Red PVT + Deformable DETR: arranca con el mundo para ver /cubos/debug_image desde el inicio.
    # El prefix usa el python del venv; los paquetes de ROS llegan por el PYTHONPATH ya sourceado.
    detector = Node(
        package='mycobot_280_cell', executable='cube_detector_node.py',
        output='screen',
        prefix=[LaunchConfiguration('venv_python'), ' '],
        parameters=[{'use_sim_time': True, 'model_path': LaunchConfiguration('model_path')}],
        condition=IfCondition(launch_detector),
    )

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'config', 'cell.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'cell.sdf')),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('launch_detector', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=os.path.join(WS, 'models_ia', 'ckpt_pvt')),
        DeclareLaunchArgument('venv_python', default_value=os.path.join(WS, '.venv', 'bin', 'python3')),
        resources,
        models,
        gz,
        rsp,
        spawn,
        bridge,
        arm_controller,
        gripper_mimic,
        detector,
        rviz,
    ])
