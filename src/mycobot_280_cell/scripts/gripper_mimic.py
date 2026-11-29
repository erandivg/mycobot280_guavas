#!/usr/bin/env python3
"""Hace en Gazebo lo que <mimic> hace en RViz para el gripper adaptativo (dartsim no soporta mimic).

Solo gripper_controller sigue el comando /mycobot/gripper/cmd_pos (es el "servo"). Este
nodo lee su ángulo MEDIDO en /joint_states y se lo manda a los otros cinco joints
(/mycobot/gripper/<joint>/cmd_pos). Así, cuando un objeto frena al dedo, el otro dedo se
queda simétrico y las yemas paralelas, como en el gripper real (un servo, dedos acoplados
por engranes), en lugar de seguir girando hacia el comando.

Uso (lo arranca gazebo.launch.py):
  ros2 run mycobot_280_cell gripper_mimic.py --ros-args -p use_sim_time:=true
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

DRIVER = 'gripper_controller'
FOLLOWERS = ['gripper_base_to_gripper_right3', 'gripper_base_to_gripper_left2',
             'gripper_left3_to_gripper_left1', 'gripper_base_to_gripper_right2',
             'gripper_right3_to_gripper_right1']


class GripperMimic(Node):
    def __init__(self):
        super().__init__('gripper_mimic')
        self.declare_parameter('decimation', 3)          # /joint_states llega a ~750 Hz
        self.decimation = self.get_parameter('decimation').value
        self.n = 0
        self.pubs = [self.create_publisher(Float64, f'/mycobot/gripper/{f}/cmd_pos', 10)
                     for f in FOLLOWERS]
        self.create_subscription(JointState, '/joint_states', self.on_js, qos_profile_sensor_data)

    def on_js(self, msg):
        self.n += 1
        if self.n % self.decimation:
            return
        if DRIVER not in msg.name:
            return
        cmd = Float64(data=msg.position[msg.name.index(DRIVER)])
        for pub in self.pubs:
            pub.publish(cmd)


def main():
    rclpy.init()
    node = GripperMimic()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
