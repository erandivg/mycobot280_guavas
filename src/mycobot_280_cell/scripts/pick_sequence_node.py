#!/usr/bin/env python3
"""Secuencia de agarres: toma un cubo, lo suelta en una casilla y sigue con el siguiente.

Por cada cubo de `sequence` (por defecto rojo -> azul -> amarillo) crea en este mismo proceso un
servo visual nuevo (visual_servo_node.VisualServo) con ese objetivo, y espera al ejecutor,
que debe correr con place:=true:
  servo READY  -> el ejecutor agarra y coloca -> /grasp/result COLOCADO -> siguiente cubo
  servo ABORT, o resultado AGARRE_FALLIDO / ABORT -> reintenta el mismo cubo (max_attempts)
Al terminar lleva el brazo a home.

Uso (con gazebo.launch.py corriendo):
  ros2 launch mycobot_280_cell pick_sequence.launch.py [sequence:=cubo_rojo,cubo_azul,cubo_amarillo]
"""
import os
import sys

import rclpy
from builtin_interfaces.msg import Duration as DurMsg
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mycobot_kin import ARM_JOINTS  # noqa: E402
from visual_servo_node import SEARCH_POSES, VisualServo  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HOME = SEARCH_POSES[:6]


class PickSequence(Node):
    def __init__(self, executor):
        super().__init__('pick_sequence')
        P = self.declare_parameter
        P('sequence', 'cubo_rojo,cubo_azul,cubo_amarillo')
        P('max_attempts', 3)
        P('start_delay', 2.0)              # s: deja pasar el /grasp/result latched de corridas viejas

        g = lambda n: self.get_parameter(n).value
        self.sequence = [c.strip() for c in g('sequence').split(',') if c.strip()]
        self.max_attempts = g('max_attempts')
        self.start_delay = g('start_delay')

        self.executor = executor
        self.servo = None
        self.retired = []                  # servos ya quitados del executor, por destruir
        self.i, self.attempt = 0, 0
        self.waiting_result = False        # True desde que el servo llega a READY
        self.summary = []
        self.t0 = None
        self.done = False

        self.create_subscription(String, '/grasp/result', self.on_result, LATCHED)
        self.traj_pub = self.create_publisher(
            JointTrajectory, '/arm_group_controller/joint_trajectory', 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'Secuencia: {" -> ".join(self.sequence)} '
                               f'(hasta {self.max_attempts} intentos por cubo)')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------ servo
    def start_servo(self):
        self.attempt += 1
        target = self.sequence[self.i]
        self.get_logger().info(f'=== {target}: intento {self.attempt}/{self.max_attempts} '
                               f'(cubo {self.i + 1}/{len(self.sequence)}) ===')
        self.servo = VisualServo(parameter_overrides=[
            Parameter('target', value=target),
            Parameter('use_sim_time', value=self.get_parameter('use_sim_time').value)])
        self.executor.add_node(self.servo)
        self.waiting_result = False

    def drop_servo(self):
        """Lo quita del executor; se destruye en el siguiente tick (no dentro de un callback
        del mismo ciclo de espera, que aún puede tener entidades suyas listas)."""
        if self.servo is not None:
            self.executor.remove_node(self.servo)
            self.retired.append(self.servo)
            self.servo = None

    # ------------------------------------------------------------------ lógica
    def step(self):
        while self.retired:
            self.retired.pop().destroy_node()
        if self.done:
            return
        t = self.now()
        if t <= 0.0:                                     # aún no llega /clock
            return
        if self.t0 is None:
            self.t0 = t
        if self.servo is None:
            if t - self.t0 >= self.start_delay:
                self.start_servo()
            return
        if self.servo.phase == 'READY':
            self.waiting_result = True
        elif self.servo.phase == 'ABORT':
            self.get_logger().warn(f'El servo abortó con {self.sequence[self.i]}')
            self.next_attempt('servo ABORT')

    def on_result(self, msg):
        if not self.waiting_result:                      # latched de antes, o sin traspaso aún
            return
        r = msg.data
        if r == 'AGARRE_OK':
            self.get_logger().info(f'{self.sequence[self.i]} agarrado, llevándolo a su casilla')
        elif r == 'COLOCADO':
            self.get_logger().info(f'{self.sequence[self.i]} COLOCADO')
            self.summary.append((self.sequence[self.i], 'COLOCADO', self.attempt))
            self.next_cube()
        else:
            self.get_logger().warn(f'{self.sequence[self.i]}: {r}')
            self.next_attempt(r)

    def next_attempt(self, why):
        self.drop_servo()
        if self.attempt >= self.max_attempts:
            self.get_logger().error(f'{self.sequence[self.i]}: sin éxito tras {self.attempt} '
                                    f'intentos ({why}), sigo con el siguiente')
            self.summary.append((self.sequence[self.i], why, self.attempt))
            self.next_cube()
            return
        self.start_servo()

    def next_cube(self):
        self.drop_servo()
        self.i += 1
        self.attempt = 0
        if self.i < len(self.sequence):
            self.start_servo()
            return
        self.done = True
        self.go_home()
        lines = [f'  {c}: {r} (intentos {n})' for c, r, n in self.summary]
        self.get_logger().info('Secuencia terminada:\n' + '\n'.join(lines))

    def go_home(self, seconds=4.0):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in HOME]
        pt.time_from_start = DurMsg(sec=int(seconds))
        msg.points = [pt]
        self.traj_pub.publish(msg)


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    node = PickSequence(executor)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        if node.servo is not None:
            node.servo.stop()
    node.drop_servo()
    for s in node.retired:
        s.destroy_node()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
