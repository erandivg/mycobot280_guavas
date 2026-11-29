#!/usr/bin/env python3
"""Sustituto de joint_trajectory_controller para el myCobot 280 en Gazebo Harmonic.

El gz_ros2_control de Humble está compilado para Fortress, así que en Gazebo cada
articulación tiene su propio JointPositionController (/mycobot/<joint>/cmd_pos). Este nodo
recibe trayectorias igual que el JTC de ros2_control, las interpola y manda la referencia
a esos controladores a 100 Hz.

Interfaz (mismo nombre que en mycobot_280_moveit2/config/moveit_controllers.yaml):
  /arm_group_controller/joint_trajectory          trajectory_msgs/JointTrajectory (tópico)
  /arm_group_controller/follow_joint_trajectory   control_msgs/FollowJointTrajectory (acción)

Semántica como la del JTC:
  - Una trayectoria nueva reemplaza a la actual (la acción en curso termina como abortada).
  - El primer tramo arranca de la referencia actual (no de la posición medida, que va
    atrasada), así los comandos de una sola muestra del servo visual se encadenan sin saltos.
  - Si todos los puntos traen velocidades se interpola con splines cúbicos de Hermite; si
    no, linealmente en posición.
  - Al terminar, la referencia se queda en el último punto (los controladores de Gazebo
    mantienen el último comando).
  - header.stamp = 0 -> empieza ya; si no, empieza en ese instante.

Uso:
  ros2 run mycobot_280_cell arm_trajectory_controller.py --ros-args -p use_sim_time:=true
"""
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory

ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']
# Límites del xacro (mycobot_280_gripper_camera.urdf.xacro)
LOWER = np.array([-2.9321, -2.4434, -2.6179, -2.6179, -2.7052, -3.14159])
UPPER = np.array([2.9321, 2.4434, 2.6179, 2.6179, 2.7925, 3.14159])


def dur(d):
    return d.sec + d.nanosec * 1e-9


class Segments:
    """Trayectoria por tramos en tiempo absoluto (s). Cada tramo: t0, t1, q0, q1, v0, v1."""

    def __init__(self, t_start, q_start, v_start, times, pos, vel):
        self.cubic = vel is not None
        self.t = [t_start] + [t_start + t for t in times]
        self.q = [q_start] + pos
        self.v = [v_start] + (vel if self.cubic else [None] * len(pos))

    @property
    def t_end(self):
        return self.t[-1]

    @property
    def q_end(self):
        return self.q[-1]

    def sample(self, t):
        """(q, qd) en el instante t."""
        if t >= self.t[-1]:
            return self.q[-1], np.zeros(6)
        if t <= self.t[0]:
            return self.q[0], np.zeros(6)
        i = int(np.searchsorted(self.t, t, side='right')) - 1
        t0, t1 = self.t[i], self.t[i + 1]
        h = max(t1 - t0, 1e-9)
        s = (t - t0) / h
        q0, q1 = self.q[i], self.q[i + 1]
        if not self.cubic:
            return q0 + s * (q1 - q0), (q1 - q0) / h
        v0, v1 = self.v[i] * h, self.v[i + 1] * h
        h00, h10 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s
        h01, h11 = -2 * s**3 + 3 * s**2, s**3 - s**2
        q = h00 * q0 + h10 * v0 + h01 * q1 + h11 * v1
        d00, d10 = 6 * s**2 - 6 * s, 3 * s**2 - 4 * s + 1
        d01, d11 = -6 * s**2 + 6 * s, 3 * s**2 - 2 * s
        qd = (d00 * q0 + d10 * v0 + d01 * q1 + d11 * v1) / h
        return q, qd


class ArmTrajectoryController(Node):
    def __init__(self):
        super().__init__('arm_group_controller')
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('goal_tolerance', 0.03)      # rad, por articulación
        self.declare_parameter('goal_time', 2.0)            # s extra para asentarse al final
        self.goal_tol = self.get_parameter('goal_tolerance').value
        self.goal_time = self.get_parameter('goal_time').value

        self.lock = threading.Lock()
        self.q = None                # posición medida
        self.q_ref = None            # última referencia mandada
        self.qd_ref = np.zeros(6)
        self.traj = None             # Segments en ejecución
        self.traj_id = 0             # cambia con cada trayectoria nueva (preempción)

        cb = ReentrantCallbackGroup()
        self.cmd_pubs = [self.create_publisher(Float64, f'/mycobot/{j}/cmd_pos', 10)
                         for j in ARM_JOINTS]
        self.create_subscription(JointState, '/joint_states', self.on_js,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(JointTrajectory, '~/joint_trajectory', self.on_topic, 10,
                                 callback_group=cb)
        self.action = ActionServer(
            self, FollowJointTrajectory, '~/follow_joint_trajectory',
            execute_callback=self.execute, goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick, callback_group=cb)
        self.get_logger().info('arm_group_controller listo (tópico ~/joint_trajectory y '
                               'acción ~/follow_joint_trajectory)')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ entradas
    def on_js(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in ARM_JOINTS):
            self.q = np.array([msg.position[idx[j]] for j in ARM_JOINTS])

    def parse(self, msg):
        """JointTrajectory -> Segments, o (None, motivo) si no es válida."""
        if self.q is None:
            return None, 'aún no llega /joint_states'
        if not msg.points:
            return None, 'trayectoria vacía'
        if sorted(msg.joint_names) != sorted(ARM_JOINTS):
            return None, f'se esperan exactamente las articulaciones {ARM_JOINTS}'
        perm = [list(msg.joint_names).index(j) for j in ARM_JOINTS]
        times, pos, vel = [], [], []
        has_vel = all(len(p.velocities) == 6 for p in msg.points)
        for p in msg.points:
            if len(p.positions) != 6:
                return None, 'cada punto debe traer 6 posiciones'
            t = dur(p.time_from_start)
            if times and t <= times[-1]:
                return None, 'time_from_start debe ser creciente'
            times.append(t)
            pos.append(np.clip(np.array(p.positions)[perm], LOWER, UPPER))
            if has_vel:
                vel.append(np.array(p.velocities)[perm])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t_start = max(stamp, self.now()) if stamp > 0 else self.now()
        with self.lock:
            q0 = self.q.copy() if self.q_ref is None else self.q_ref.copy()
            v0 = self.qd_ref.copy() if has_vel else None
        if times[0] <= 0.0:          # el primer punto es "ya": no hay tramo de enlace
            q0 = pos[0]
            times[0] = 1e-3
        return Segments(t_start, q0, v0, times, pos, vel if has_vel else None), ''

    def start(self, seg):
        with self.lock:
            self.traj = seg
            self.traj_id += 1
            return self.traj_id

    def on_topic(self, msg):
        seg, why = self.parse(msg)
        if seg is None:
            self.get_logger().warn(f'trayectoria rechazada: {why}', throttle_duration_sec=2.0)
            return
        self.start(seg)

    # ------------------------------------------------------------------ acción
    def on_goal(self, goal):
        seg, why = self.parse(goal.trajectory)
        if seg is None:
            self.get_logger().warn(f'goal rechazado: {why}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, gh):
        res = FollowJointTrajectory.Result()
        seg, why = self.parse(gh.request.trajectory)
        if seg is None:
            gh.abort()
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            res.error_string = why
            return res
        my_id = self.start(seg)
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = ARM_JOINTS
        while rclpy.ok():
            time.sleep(0.02)
            with self.lock:
                preempted = self.traj_id != my_id
                q_ref = None if self.q_ref is None else self.q_ref.copy()
            if preempted:
                gh.abort()
                res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                res.error_string = 'reemplazada por otra trayectoria'
                return res
            if gh.is_cancel_requested:
                with self.lock:              # quedarse donde está la referencia
                    self.traj = None
                    self.traj_id += 1
                gh.canceled()
                res.error_string = 'cancelada'
                return res
            t = self.now()
            if q_ref is not None and self.q is not None:
                fb.desired.positions = q_ref.tolist()
                fb.actual.positions = self.q.tolist()
                fb.error.positions = (q_ref - self.q).tolist()
                gh.publish_feedback(fb)
            if t < seg.t_end:
                continue
            err = float(np.max(np.abs(seg.q_end - self.q)))
            if err <= self.goal_tol:
                gh.succeed()
                res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return res
            if t > seg.t_end + self.goal_time:
                gh.abort()
                res.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                res.error_string = f'error final {err:.3f} rad > {self.goal_tol} rad'
                return res
        gh.abort()
        return res

    # ------------------------------------------------------------------ lazo
    def tick(self):
        with self.lock:
            if self.traj is None:
                return
            q, qd = self.traj.sample(self.now())
            self.q_ref, self.qd_ref = q, qd
            done = self.now() >= self.traj.t_end
            if done:
                self.traj = None
        for pub, x in zip(self.cmd_pubs, q):
            pub.publish(Float64(data=float(x)))


def main():
    rclpy.init()
    node = ArmTrajectoryController()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
