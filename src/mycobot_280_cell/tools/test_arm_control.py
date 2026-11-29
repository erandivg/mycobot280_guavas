#!/usr/bin/env python3
"""Prueba del arm_group_controller con la simulación corriendo (gazebo.launch.py).

  1. Acción FollowJointTrajectory: home -> pose A (lineal, 2 puntos) -> pose B (cúbica,
     con velocidades) -> home. Reporta resultado, error final y error de seguimiento.
  2. Tópico ~/joint_trajectory en streaming a 20 Hz con un punto y horizonte de 0.15 s,
     como lo usa el servo visual: seno en joint1 y joint4.

  python3 tools/test_arm_control.py --ros-args -p use_sim_time:=true
"""
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']
HOME = [0.3029, -0.3744, -0.9560, -0.2482, 0.0024, 0.3029]
POSE_A = [-0.4, -0.2, -0.8, -0.5, 0.2, -0.4]
POSE_B = [0.8, -0.5, -1.0, 0.0, -0.2, 1.0]


def d(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


class Tester(Node):
    def __init__(self):
        super().__init__('test_arm_control')
        self.q = None
        self.create_subscription(JointState, '/joint_states', self.on_js, qos_profile_sensor_data)
        self.ac = ActionClient(self, FollowJointTrajectory,
                               '/arm_group_controller/follow_joint_trajectory')
        self.pub = self.create_publisher(JointTrajectory, '/arm_group_controller/joint_trajectory', 10)

    def on_js(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in ARM_JOINTS):
            self.q = np.array([msg.position[idx[j]] for j in ARM_JOINTS])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sim_s):
        t0 = self.now()
        while self.now() - t0 < sim_s:
            rclpy.spin_once(self, timeout_sec=0.01)

    def run_goal(self, name, points):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        for t, q, v in points:
            p = JointTrajectoryPoint(positions=list(q), time_from_start=d(t))
            if v is not None:
                p.velocities = list(v)
            goal.trajectory.points.append(p)
        fut = self.ac.send_goal_async(goal, feedback_callback=self.on_fb)
        self.max_track = 0.0
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if not gh.accepted:
            print(f'[{name}] RECHAZADO')
            return False
        t0 = time.time()
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        r = rf.result().result
        err = float(np.max(np.abs(self.q - np.array(points[-1][1]))))
        ok = r.error_code == 0
        print(f'[{name}] {"OK " if ok else "FALLA"} código={r.error_code} {r.error_string!r} '
              f'error final={err:.4f} rad  seguimiento máx={self.max_track:.3f} rad  '
              f'({time.time() - t0:.1f} s reales)')
        return ok

    def on_fb(self, fb):
        e = fb.feedback.error.positions
        if e:
            self.max_track = max(self.max_track, float(np.max(np.abs(e))))

    def stream(self, seconds=6.0, hz=20.0, horizon=0.15):
        q0 = self.q.copy()
        t0 = self.now()
        errs = []
        next_t = t0
        while self.now() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.002)
            t = self.now()
            if t < next_t:
                continue
            next_t += 1.0 / hz
            s = t - t0
            # Cada comando apunta a ref(s + h) en h segundos: en régimen la referencia
            # interpolada queda ~ref(s), así que el error se mide contra ref(s).
            ref = q0.copy()
            ref[0] += 0.4 * math.sin(2 * math.pi * s / 3.0)
            ref[3] += 0.3 * math.sin(2 * math.pi * s / 3.0)
            if s > 1.0:
                errs.append(float(np.max(np.abs(self.q - ref))))
            ahead = q0.copy()
            ahead[0] += 0.4 * math.sin(2 * math.pi * (s + horizon) / 3.0)
            ahead[3] += 0.3 * math.sin(2 * math.pi * (s + horizon) / 3.0)
            msg = JointTrajectory(joint_names=ARM_JOINTS)
            msg.points = [JointTrajectoryPoint(positions=ahead.tolist(), time_from_start=d(horizon))]
            self.pub.publish(msg)
        print(f'[streaming 20 Hz] error vs referencia: medio={np.mean(errs):.3f} '
              f'máx={np.max(errs):.3f} rad ({len(errs)} muestras)')


def main():
    rclpy.init()
    n = Tester()
    print('esperando /joint_states y la acción...')
    while n.q is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.ac.wait_for_server()
    n.run_goal('home', [(2.0, HOME, None)])
    n.run_goal('A lineal', [(1.5, np.add(HOME, POSE_A) / 2, None), (3.0, POSE_A, None)])
    mid = np.add(POSE_A, POSE_B) / 2
    vmid = (np.array(POSE_B) - np.array(POSE_A)) / 3.0
    n.run_goal('B cúbica', [(1.5, mid, vmid), (3.0, POSE_B, [0.0] * 6)])
    n.run_goal('home', [(2.5, HOME, None)])
    n.stream()
    n.run_goal('home', [(1.0, HOME, None)])
    rclpy.shutdown()


if __name__ == '__main__':
    main()
