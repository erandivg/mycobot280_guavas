#!/usr/bin/env python3
"""Nivel inferior: ejecuta el agarre cuando el servo visual deja el brazo en pre-agarre.

Espera   /grasp/state == READY  y  /grasp/handoff (pose del cubo en 'world', medida de cerca)
Secuencia: WAIT -> DESCEND -> CLOSE -> LIFT -> (resultado) -> WAIT
     con place:=true, tras AGARRE_OK:  -> TRANSFER -> LOWER -> RELEASE -> RETREAT -> WAIT
  El nodo queda activo: después de cada intento vuelve a WAIT para el siguiente.
  Solo acepta traspasos POSTERIORES a su arranque y más nuevos que el último usado: los
  mensajes son "latched", y un servo de una corrida anterior que siga vivo en READY no
  debe disparar un agarre con una pose vieja.
  DESCEND  abre el gripper y baja en vertical (control P cartesiano + DLS) hasta que las
           yemas rodean el cubo, manteniendo la orientación con la que lo dejó el servo (ya
           alineada al cubo). Por debajo de ~7 cm la cámara no mide profundidad: este
           tramo es a ciegas.
  CLOSE    cierra el gripper (comando más allá del ancho del cubo: el cubo lo detiene).
  LIFT     sube y verifica el agarre con el ángulo de gripper_controller: si se quedó
           frenado antes del comando, hay cubo entre las yemas.
  TRANSFER lleva el cubo, a la altura de subida, sobre la siguiente casilla de place_slots
           (si en el camino el gripper cierra hasta el comando, el cubo se cayó).
  LOWER    baja hasta dejar el cubo a place_drop de la mesa. Si el cubo toca antes (la mesa o
           un cubo vecino) y el TCP deja de bajar, o se agota el tiempo, lo suelta ahí mismo.
  RELEASE  abre el gripper.
  RETREAT  sube en vertical, lejos del cubo.
Publica  /grasp/result  (AGARRE_OK | AGARRE_FALLIDO | ABORT, y con place:=true COLOCADO al final)

Uso:
  ros2 run mycobot_280_cell grasp_executor_node.py --ros-args -p use_sim_time:=true
"""
import math
import os
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration as DurMsg
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mycobot_kin import (ARM_JOINTS, BASE_LINK, TOOL_LINK, Arm, dls,  # noqa: E402
                         orient_error, quat_to_rot)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
GRIP_JOINT = 'gripper_controller'


def tf_mat(t):
    T = np.eye(4)
    r = t.transform.rotation
    T[:3, :3] = quat_to_rot(r.x, r.y, r.z, r.w)
    tr = t.transform.translation
    T[:3, 3] = [tr.x, tr.y, tr.z]
    return T


class GraspExecutor(Node):
    def __init__(self):
        super().__init__('grasp_executor')
        P = self.declare_parameter
        P('dry_run', False)
        P('rate_hz', 20.0)
        P('kp', 2.0)
        P('ko', 1.5)
        P('vmax_slow', 0.03)
        P('wmax', 0.6)
        P('qdot_max', 0.6)
        P('lambda_dls', 0.02)
        P('horizon', 0.25)
        # TCP (centro de las yemas con el gripper abierto) sobre la base del cubo. Al cerrar, las
        # yemas avanzan ~9 mm hasta tocar un cubo de 25 mm y sus puntas quedan 22 mm debajo
        # del TCP: más bajo que esto, las puntas chocan con la mesa antes de apretar el cubo.
        P('grasp_height', 0.026)
        P('lift_height', 0.06)
        P('cube_width', 0.025)
        P('grip_open', 0.10)               # rad de gripper_controller: ~42 mm entre yemas
        P('grip_close', -0.65)             # comando de cierre (~9 mm): el cubo lo frena antes
        P('grip_min_stop', 0.08)           # rad: frenado al menos esto antes del comando = hay cubo
        P('grip_max_stop', -0.20)          # rad: si quedó por encima, casi no cerró
        P('close_time', 2.0)
        P('handoff_max_age', 30.0)         # s: ignora handoffs viejos
        # Colocación (place:=true): casillas (x, y) en 'world', una por cubo, concatenadas. Van
        # al costado +y de la mesa, lejos de los cubos y a 8 cm entre sí para que el gripper
        # no toque el cubo de la casilla vecina.
        P('place', False)
        P('place_slots', [0.01, 0.18, 0.09, 0.18, 0.17, 0.18])
        P('place_drop', 0.004)             # m sobre la altura de agarre al soltar
        P('vmax_transfer', 0.05)           # m/s en TRANSFER

        g = lambda n: self.get_parameter(n).value
        self.dry_run = g('dry_run')
        self.dt = 1.0 / g('rate_hz')
        self.kp, self.ko = g('kp'), g('ko')
        self.vslow, self.wmax = g('vmax_slow'), g('wmax')
        self.qdot_max, self.lam, self.horizon = g('qdot_max'), g('lambda_dls'), g('horizon')
        self.grasp_h, self.lift_h, self.cube_w = g('grasp_height'), g('lift_height'), g('cube_width')
        self.grip_open, self.grip_close = g('grip_open'), g('grip_close')
        self.grip_min_stop, self.grip_max_stop = g('grip_min_stop'), g('grip_max_stop')
        self.close_time = g('close_time')
        self.max_age = g('handoff_max_age')
        self.place = g('place')
        sl = list(g('place_slots'))
        self.slots = [np.array(sl[i:i + 2]) for i in range(0, len(sl) - 1, 2)]
        self.place_drop, self.vmax_transfer = g('place_drop'), g('vmax_transfer')
        self.slot_i = 0
        self.z_hist = []                    # (t, z del TCP) en LOWER, para detectar que se frenó

        self.arm = Arm()
        self.calibrated = False
        self.js, self.q = {}, None
        self.ready, self.handoff = False, None      # handoff = (centro, yaw, sello)
        self.t_start, self.last_used, self.t_clock = None, -1e18, None
        self.ignored = None
        self.dead = False
        self.R_hold = self.xy = None
        self.z_grasp = self.z_lift = self.z_min = None
        self.phase, self.t_phase, self.t_ok = 'WAIT', self.now(), None
        self.timeouts = {'DESCEND': 40, 'CLOSE': 15, 'LIFT': 40,
                         'TRANSFER': 40, 'LOWER': 15, 'RELEASE': 15, 'RETREAT': 30}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states', self.on_js, qos_profile_sensor_data)
        self.create_subscription(String, '/grasp/state', self.on_state, LATCHED)
        self.create_subscription(PoseStamped, '/grasp/handoff', self.on_handoff, LATCHED)
        self.traj_pub = self.create_publisher(
            JointTrajectory, '/arm_group_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(Float64, '/mycobot/gripper/cmd_pos', 10)
        self.result_pub = self.create_publisher(String, '/grasp/result', LATCHED)
        self.create_timer(self.dt, self.step)
        self.get_logger().info('Ejecutor de agarre: esperando READY del servo visual (queda activo '
                               'entre intentos)')

    # ------------------------------------------------------------------ utilidades
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def to(self, phase):
        self.get_logger().info(f'--> {phase}')
        self.phase, self.t_phase, self.t_ok = phase, self.now(), None
        self.z_hist = []

    def publish_result(self, result):
        m = String()
        m.data = result
        self.result_pub.publish(m)

    def finish(self, result, msg, error=False):
        """Publica el resultado y vuelve a WAIT para el siguiente intento.
        (El gripper se deja como está: si hay cubo agarrado, no se suelta.)"""
        (self.get_logger().error if error else self.get_logger().info)(msg)
        self.publish_result(result)
        self.get_logger().info('Listo para el siguiente intento: relanza el servo visual')
        self.to('WAIT')

    def on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.js[n] = p
        if all(j in self.js for j in ARM_JOINTS):
            self.q = np.array([self.js[j] for j in ARM_JOINTS])

    def on_state(self, msg):
        self.ready = msg.data == 'READY'

    def on_handoff(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        self.handoff = (np.array([p.x, p.y, p.z]), 2.0 * math.atan2(o.z, o.w), stamp)

    def fresh_handoff(self):
        """True si hay un traspaso nuevo, posterior al arranque y al último usado."""
        if not self.ready or self.handoff is None or self.t_start is None:
            return False
        stamp = self.handoff[2]
        if stamp > max(self.t_start, self.last_used) and self.now() - stamp < self.max_age:
            return True
        if stamp == self.last_used:                      # el que acabamos de usar: nada que avisar
            return False
        if self.ignored != stamp:                        # avisar una vez por traspaso viejo
            self.ignored = stamp
            self.get_logger().warn(f'READY de una corrida anterior (sello {stamp:.1f} s): ignorado. '
                                   f'Si el servo viejo sigue abierto, ciérralo con Ctrl+C')
        return False

    def grip(self, pos):
        if self.dry_run:
            return
        self.grip_pub.publish(Float64(data=float(pos)))

    def send_dq(self, dq):
        if self.dry_run:
            return
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = (self.q + dq * self.horizon).tolist()
        pt.time_from_start = DurMsg(sec=int(self.horizon), nanosec=int((self.horizon % 1) * 1e9))
        msg.points = [pt]
        self.traj_pub.publish(msg)

    def settled(self, err, tol, hold):
        t = self.now()
        if err < tol:
            if self.t_ok is None:
                self.t_ok = t
            return t - self.t_ok >= hold
        self.t_ok = None
        return False

    def stalled(self, z, z_des, window=1.0, eps=0.001, near=0.015):
        """En LOWER: el TCP lleva `window` s sin bajar más de eps y está a menos de `near` de la meta."""
        t = self.now()
        self.z_hist = [(ti, zi) for ti, zi in self.z_hist if t - ti <= window] + [(t, z)]
        if t - self.t_phase < 2.0 or t - self.z_hist[0][0] < 0.9 * window:
            return False
        return self.z_hist[0][1] - z < eps and z - z_des < near

    def go(self, z_des, J, T, vmax=None):
        """Paso P cartesiano hacia (xy fijo, z_des) con orientación fija. Devuelve el error."""
        p, R = T[:3, 3], T[:3, :3]
        p_des = np.array([self.xy[0], self.xy[1], max(z_des, self.z_min)])
        e_p = p_des - p
        v = self.kp * e_p
        n = np.linalg.norm(v)
        vmax = vmax or self.vslow
        if n > vmax:
            v *= vmax / n
        w = self.ko * orient_error(R, self.R_hold)
        n = np.linalg.norm(w)
        if n > self.wmax:
            w *= self.wmax / n
        self.send_dq(dls(J, np.concatenate([v, w]), self.lam, self.qdot_max, self.q))
        return float(np.linalg.norm(e_p))

    # ------------------------------------------------------------------ fases
    def calibrate(self):
        try:
            T_wb = tf_mat(self.tf_buffer.lookup_transform('world', BASE_LINK, Time()))
            T_wt = tf_mat(self.tf_buffer.lookup_transform('world', TOOL_LINK, Time()))
        except Exception as e:
            self.get_logger().warn(f'Esperando TF: {e}', throttle_duration_sec=3.0)
            return False
        off = self.arm.calibrate(self.q, T_wb, T_wt)
        if off > 0.005:
            self.get_logger().error(f'ABORTADO: la cinemática no coincide con TF ({off:.3f} m)')
            self.dead = True
            return False
        self.calibrated = True
        return True

    def start(self):
        """Toma el control: fija xy del cubo, alturas medidas y orientación actual."""
        c, yaw, stamp = self.handoff
        self.last_used = stamp
        _, T = self.arm.jacobian(self.q)
        base = c[2] - self.cube_w / 2
        self.xy = c[:2]
        self.R_hold = T[:3, :3].copy()                  # la que dejó el servo (alineada al cubo)
        self.z_grasp = base + self.grasp_h
        self.z_lift = max(T[2, 3], self.z_grasp + self.lift_h)   # de vuelta a la altura de pre-agarre
        self.z_min = self.z_grasp - 0.003
        off = np.linalg.norm(T[:2, 3] - self.xy) * 1000
        self.get_logger().info(
            f'Handoff: cubo en [{c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}], yaw {math.degrees(yaw):.1f}° | '
            f'TCP a {off:.1f} mm en xy | agarre z={self.z_grasp:.3f}, subida z={self.z_lift:.3f}')
        if off > 5.0:
            self.finish('ABORT', f'ABORTADO: el TCP está a {off:.0f} mm del cubo en xy '
                                 f'(el servo no terminó de centrar)', True)
            return
        self.to('DESCEND')

    def step(self):
        if self.dead or self.q is None:
            return
        t = self.now()
        if t <= 0.0:                                     # aún no llega /clock
            return
        if self.t_start is None:
            self.t_start = t
        if self.t_clock is not None and t < self.t_clock - 1.0:
            self.get_logger().warn('El reloj de la simulación volvió a cero (¿se reinició Gazebo?): '
                                   'reinicio el ejecutor')
            self.t_start, self.last_used, self.calibrated = t, -1e18, False
            self.ready, self.handoff = False, None
            self.to('WAIT')
        self.t_clock = t
        if not self.calibrated and not self.calibrate():
            return
        if self.phase == 'WAIT':
            if self.fresh_handoff():
                self.start()
            return

        J, T = self.arm.jacobian(self.q)
        p = T[:3, 3]
        if self.phase == 'LOWER' and self.now() - self.t_phase > self.timeouts['LOWER']:
            self.get_logger().warn(f'Tiempo agotado en LOWER a z={p[2]:.3f}: suelto el cubo aquí')
            self.to('RELEASE')
            return
        if self.now() - self.t_phase > self.timeouts[self.phase]:
            why = f'tiempo agotado en {self.phase} (TCP en {np.round(p, 3)})'
            if self.phase == 'DESCEND' and p[2] > self.z_grasp + 0.005:
                why += (f': se quedó {(p[2] - self.z_grasp) * 1000:.0f} mm arriba, '
                        f'probablemente una yema está apoyada sobre el cubo')
            self.finish('ABORT', f'ABORTADO: {why}', True)
            return

        if self.phase == 'DESCEND':
            self.grip(self.grip_open)
            if self.settled(self.go(self.z_grasp, J, T), 0.002, 0.5):
                self.to('CLOSE')
        elif self.phase == 'CLOSE':
            self.grip(self.grip_close)
            self.go(self.z_grasp, J, T)
            self.get_logger().info(f'CLOSE {GRIP_JOINT} = {self.js.get(GRIP_JOINT, float("nan")):+.3f} rad',
                                   throttle_duration_sec=0.25)
            if self.now() - self.t_phase > self.close_time:
                self.to('LIFT')
        elif self.phase == 'LIFT':
            self.grip(self.grip_close)
            if self.settled(self.go(self.z_lift, J, T), 0.004, 0.5):
                self.verify()
        elif self.phase == 'TRANSFER':
            self.grip(self.grip_close)
            a = self.js.get(GRIP_JOINT)
            if a is not None and a <= self.grip_close + self.grip_min_stop:
                self.finish('AGARRE_FALLIDO', f'El cubo se cayó en TRANSFER ({GRIP_JOINT} = {a:+.3f} '
                                              f'rad, cerró hasta el comando)', True)
                return
            if self.settled(self.go(self.z_lift, J, T, self.vmax_transfer), 0.003, 0.5):
                self.to('LOWER')
        elif self.phase == 'LOWER':
            self.grip(self.grip_close)
            z_place = self.z_grasp + self.place_drop
            err = self.go(z_place, J, T)
            self.get_logger().info(f'LOWER z={p[2]:.3f} (meta {z_place:.3f})', throttle_duration_sec=1.0)
            if self.settled(err, 0.002, 0.5):
                self.to('RELEASE')
            elif self.stalled(p[2], z_place):
                self.get_logger().warn(f'El cubo tocó antes de llegar ({(p[2] - z_place) * 1000:.0f} mm '
                                       f'arriba de la meta): lo suelto aquí')
                self.to('RELEASE')
        elif self.phase == 'RELEASE':
            self.grip(self.grip_open)
            self.go(self.z_grasp + self.place_drop, J, T)
            if self.now() - self.t_phase > self.close_time:
                self.to('RETREAT')
        elif self.phase == 'RETREAT':
            self.grip(self.grip_open)
            if self.settled(self.go(self.z_lift, J, T), 0.004, 0.3):
                slot = self.slots[self.slot_i % len(self.slots)]
                self.slot_i += 1
                self.finish('COLOCADO', f'COLOCADO en la casilla {self.slot_i} '
                                        f'[{slot[0]:.3f}, {slot[1]:.3f}]')

    def verify(self):
        a = self.js.get(GRIP_JOINT)
        if a is None:
            self.finish('AGARRE_FALLIDO', f'No llega {GRIP_JOINT} a /joint_states', True)
            return
        if a > self.grip_max_stop:
            res, txt = 'AGARRE_FALLIDO', 'AGARRE FALLIDO (el gripper casi no cerró)'
        elif a > self.grip_close + self.grip_min_stop:
            res, txt = 'AGARRE_OK', 'AGARRE OK (el gripper se frenó en el cubo)'
        else:
            res, txt = 'AGARRE_FALLIDO', 'AGARRE FALLIDO (cerró hasta el comando: no hay cubo)'
        msg = f'{GRIP_JOINT} = {a:+.3f} rad (comando {self.grip_close:+.2f}) -> {txt}'
        if res == 'AGARRE_OK' and self.place:
            self.get_logger().info(msg)
            self.publish_result(res)
            self.xy = self.slots[self.slot_i % len(self.slots)].copy()
            self.get_logger().info(f'Llevando el cubo a la casilla {self.slot_i % len(self.slots) + 1} '
                                   f'[{self.xy[0]:.3f}, {self.xy[1]:.3f}]')
            self.to('TRANSFER')
            return
        self.finish(res, msg)


def main():
    rclpy.init()
    node = GraspExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
