#!/usr/bin/env python3
"""Nivel superior: lleva el brazo a la pose de pre-agarre usando SOLO la imagen (IBVS).

Secuencia:  CALIB -> SEARCH -> APPROACH -> READY (handoff al grasp_executor)
  CALIB     comprueba la cinemática contra TF, lee la transformada gripper_tcp -> cámara y
            con ella calcula la meta en la imagen s* (la cámara va a un costado del gripper).
  SEARCH    recorre poses de exploración genéricas (no dependen de dónde esté el cubo)
            hasta que el detector reporta el objetivo de forma estable.
  APPROACH  servo visual: lleva la cara superior del cubo a s*, es decir, gripper_tcp
            justo encima del cubo, a d_pre de su cara superior, y con los dedos
            perpendiculares a dos caras. La herramienta se mantiene cenital con un lazo de
            orientación aparte.
  READY     publica /grasp/handoff (pose del cubo en 'world', medida de cerca) y deja de
            mandar comandos. El nivel inferior (grasp_executor_node.py) toma el control.

Entre detecciones (~10 Hz) el lazo corre a 20 Hz: la última detección se "levanta" a
'world' con la pose de la cámara en el instante de la imagen y se vuelve a proyectar con
la pose actual. Así se compensa la latencia, y los errores de calibración entran igual en
ambos pasos y se cancelan a primer orden.

Ley de control (ver ibvs.py):  u = -λ L⁻¹ (s - s*),  s = (x, y, Z, θ),  u = (v_x, v_y, v_z, ω_z)

Uso:
  ros2 run mycobot_280_cell visual_servo_node.py --ros-args -p use_sim_time:=true -p target:=cubo_amarillo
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
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ibvs import ConvergenceFilter, features, goal_features, ibvs_step, lift  # noqa: E402
from mycobot_kin import ARM_JOINTS, BASE_LINK, TOOL_LINK, Arm, quat_to_rot  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Poses de exploración: la de inicio (cámara cenital a 0.17 m de la mesa, en x = 0.17) y la
# misma girada con joint1 a cada lado. Son genéricas (cubren la mesa al alcance del brazo),
# no dependen de dónde esté el cubo. Formato: 6 articulaciones por pose, concatenadas.
SEARCH_POSES = [
    0.3029, -0.3744, -0.9560, -0.2482, 0.0024, 0.3029,     # cámara en (0.17,  0.00)
    -0.3971, -0.3744, -0.9560, -0.2482, 0.0024, 0.3029,    # cámara girada -0.7 rad
    1.0029, -0.3744, -0.9560, -0.2482, 0.0024, 0.3029,     # cámara girada +0.7 rad
]


def tf_mat(t):
    T = np.eye(4)
    r = t.transform.rotation
    T[:3, :3] = quat_to_rot(r.x, r.y, r.z, r.w)
    tr = t.transform.translation
    T[:3, 3] = [tr.x, tr.y, tr.z]
    return T


class VisualServo(Node):
    def __init__(self, **kwargs):          # kwargs: p. ej. parameter_overrides (pick_sequence_node)
        super().__init__('visual_servo', **kwargs)
        P = self.declare_parameter
        P('target', 'cubo_amarillo')
        P('dry_run', False)                # True: calcula y registra, pero no mueve
        P('rate_hz', 20.0)
        P('lam', 1.0)                      # ganancia IBVS (1/s)
        P('vmax', 0.04)                    # m/s de la cámara
        P('wmax', 0.5)                     # rad/s alrededor del eje óptico
        P('ko', 1.5)                       # ganancia del lazo cenital
        P('qdot_max', 0.6)
        P('lambda_dls', 0.02)
        P('horizon', 0.25)
        P('d_pre', 0.07)                   # gripper_tcp -> cara superior en el pre-agarre (m)
        P('s_star_dx', 0.0)                # corrección de la meta en la imagen (normalizada),
        P('s_star_dy', 0.0)                #   por si la detección tiene un sesgo sistemático
        P('tol_xy', 0.003)                 # m (error lateral filtrado; holgura de los dedos ±7 mm)
        P('tol_z', 0.005)                  # m
        P('tol_yaw_deg', 3.0)
        P('approach_timeout', 60.0)        # s en APPROACH antes de abortar
        P('hold', 0.5)                     # s dentro de tolerancia para declarar READY
        P('table_z', 0.351)                # altura de la cubierta de la mesa
        P('z_floor', 0.06)                 # el TCP nunca baja de table_z + esto al aproximarse
        P('feat_timeout', 0.5)             # s sin detección: se detiene
        P('lost_timeout', 3.0)             # s sin detección: vuelve a SEARCH
        P('search_poses', SEARCH_POSES)
        P('search_speed', 0.35)            # rad/s
        P('dwell', 2.0)                    # s esperando detección en cada pose de búsqueda
        P('r_gate', 0.35)                  # |s - s*| normalizado: por encima, deja de acercarse
        P('r_back', 0.75)                  # |x,y| normalizado: por encima, retrocede
        P('camera_frame', 'camera_optical_frame')
        P('cube_size', 0.025)

        g = lambda n: self.get_parameter(n).value
        self.target, self.dry_run = g('target'), g('dry_run')
        self.dt = 1.0 / g('rate_hz')
        self.gains = dict(lam=g('lam'), vmax=g('vmax'), wmax=g('wmax'), ko=g('ko'),
                          lam_dls=g('lambda_dls'), qdot_max=g('qdot_max'),
                          z_floor=g('table_z') + g('z_floor'),
                          r_gate=g('r_gate'), r_back=g('r_back'), v_back=0.02)
        self.horizon, self.d_pre = g('horizon'), g('d_pre')
        self.s_star_d = np.array([g('s_star_dx'), g('s_star_dy')])
        self.tol = (g('tol_xy'), g('tol_z'), math.radians(g('tol_yaw_deg')))
        self.hold = g('hold')
        self.approach_timeout = g('approach_timeout')
        self.feat_timeout, self.lost_timeout = g('feat_timeout'), g('lost_timeout')
        sp = list(g('search_poses'))
        self.search = [np.array(sp[i:i + 6]) for i in range(0, len(sp) - 5, 6)]
        self.search_speed, self.dwell = g('search_speed'), g('dwell')
        self.cam_frame, self.cube_h = g('camera_frame'), g('cube_size')

        self.arm = Arm()
        self.T_tc = None                   # gripper_tcp -> frame óptico
        self.s_star = None
        self.f_px = None
        self.js, self.q = {}, None
        self.feat = None                   # (t_recibido, p_w, R_obj_w)
        self.conv = ConvergenceFilter()
        self.recent = []                   # detecciones recientes (t, p_w, R_w) para el traspaso
        self.q_cmd = None                  # referencia articular que se va integrando
        self.dt_real = self.dt
        self.diag = dict(t_last=None, periods=[], tf_fallback=0, n_feat=0, t_log=0.0, T_prev=None)
        self.phase, self.t_phase, self.t_ok = 'CALIB', self.now(), None
        self.search_i, self.t_arrived, self.t_sent, self.t_limit = 0, None, None, 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states', self.on_js, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f'/cubos/{self.target}/pose_cam', self.on_feat, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.traj_pub = self.create_publisher(
            JointTrajectory, '/arm_group_controller/joint_trajectory', 10)
        self.state_pub = self.create_publisher(String, '/grasp/state', LATCHED)
        self.handoff_pub = self.create_publisher(PoseStamped, '/grasp/handoff', LATCHED)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'Servo visual | objetivo {self.target} | d_pre={self.d_pre:.3f} m | '
                               f'dry_run={self.dry_run}')

    # ------------------------------------------------------------------ utilidades
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def to(self, phase):
        self.get_logger().info(f'--> {phase}')
        self.phase, self.t_phase, self.t_ok = phase, self.now(), None
        self.conv.reset()
        m = String()
        m.data = phase
        self.state_pub.publish(m)

    def abort(self, why):
        self.get_logger().error(f'ABORTADO: {why}')
        self.stop()
        self.to('ABORT')

    def on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.js[n] = p
        if all(j in self.js for j in ARM_JOINTS):
            self.q = np.array([self.js[j] for j in ARM_JOINTS])

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.f_px = msg.k[0]

    def on_feat(self, msg):
        """Detección en el frame óptico -> 'world' con la pose de la cámara en ese instante."""
        frame = msg.header.frame_id or self.cam_frame
        try:                                             # sin timeout: nunca bloquear el nodo
            t = self.tf_buffer.lookup_transform('world', frame, Time.from_msg(msg.header.stamp))
        except Exception:
            try:
                t = self.tf_buffer.lookup_transform('world', frame, Time())
                self.diag['tf_fallback'] += 1
            except Exception:
                return
        self.diag['n_feat'] += 1
        p, o = msg.pose.position, msg.pose.orientation
        theta = 2.0 * math.atan2(o.z, o.w)
        p_w, R_w = lift(np.array([p.x, p.y, p.z]), theta, tf_mat(t))
        self.feat = (self.now(), p_w, R_w)
        self.recent.append((self.now(), p_w, R_w))
        self.recent = [r for r in self.recent if self.now() - r[0] < 2.0]

    def feat_age(self):
        return 1e9 if self.feat is None else self.now() - self.feat[0]

    def send_dq(self, dq):
        """Velocidad articular -> trayectoria de un punto. La referencia se integra desde el
        último comando (no desde el q medido, que llega atrasado), y se reinicia si se aleja."""
        if self.q_cmd is None or float(np.max(np.abs(self.q_cmd - self.q))) > 0.05:
            self.q_cmd = self.q.copy()
        self.q_cmd = self.q_cmd + dq * self.dt_real
        if self.dry_run:
            return
        self.send_q(self.q_cmd + dq * self.horizon, self.horizon)

    def send_q(self, q, seconds):
        if self.dry_run:
            return
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in q]
        pt.time_from_start = DurMsg(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        msg.points = [pt]
        self.traj_pub.publish(msg)

    def stop(self):
        self.q_cmd = None
        if self.q is not None:
            self.send_q(self.q, 0.1)

    # ------------------------------------------------------------------ fases
    def calibrate(self):
        if self.q is None:
            return False
        if self.count_publishers(f'/cubos/{self.target}/pose_cam') == 0:
            self.get_logger().info('Esperando al detector (carga el modelo)...', throttle_duration_sec=5.0)
            return False
        try:
            T_wb = tf_mat(self.tf_buffer.lookup_transform('world', BASE_LINK, Time()))
            T_wt = tf_mat(self.tf_buffer.lookup_transform('world', TOOL_LINK, Time()))
            self.T_tc = tf_mat(self.tf_buffer.lookup_transform(TOOL_LINK, self.cam_frame, Time()))
        except Exception as e:
            self.get_logger().warn(f'Esperando TF: {e}', throttle_duration_sec=3.0)
            return False
        off = self.arm.calibrate(self.q, T_wb, T_wt)
        if off > 0.005:
            self.abort(f'la cinemática no coincide con TF (desfase {off:.3f} m)')
            return False
        self.s_star = goal_features(self.T_tc, self.d_pre)
        self.s_star[:2] += self.s_star_d
        c = self.T_tc[:3, 3]
        self.get_logger().info(f'Cámara en {TOOL_LINK}: [{c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}] m | meta '
                               f's* = (x {self.s_star[0]:+.3f}, y {self.s_star[1]:+.3f}, '
                               f'Z {self.s_star[2]:.3f} m, θ {math.degrees(self.s_star[3]):+.1f}°)')
        return True

    def step(self):
        t = self.now()
        self.dt_real = self.dt
        if self.diag['t_last'] is not None:
            self.dt_real = min(max(t - self.diag['t_last'], 1e-3), 0.25)   # periodo real del lazo
            self.diag['periods'].append(t - self.diag['t_last'])
            self.diag['periods'] = self.diag['periods'][-40:]
        self.diag['t_last'] = t
        if self.phase in ('READY', 'ABORT'):
            return
        if self.phase == 'CALIB':
            if self.calibrate():
                self.to('SEARCH')
            return
        if self.q is None:
            return
        if self.phase == 'SEARCH':
            self.do_search()
        elif self.phase == 'APPROACH':
            self.do_approach()

    def do_search(self):
        if self.feat_age() < 0.3:                       # el objetivo ya está a la vista
            self.to('APPROACH')
            return
        if self.search_i >= len(self.search):
            self.abort(f'{self.target} no se encontró en ninguna pose de búsqueda')
            return
        q_goal = self.search[self.search_i]
        if self.t_sent is None:                         # 1) mandar a la pose
            dur = max(3.0, float(np.max(np.abs(q_goal - self.q))) / self.search_speed)
            self.get_logger().info(f'SEARCH: pose {self.search_i + 1}/{len(self.search)} ({dur:.1f} s)')
            self.send_q(q_goal, dur)
            self.t_sent, self.t_limit = self.now(), dur + 10.0
            return
        if self.t_arrived is None:                      # 2) esperar a que llegue
            if self.dry_run or float(np.max(np.abs(q_goal - self.q))) < 0.02:
                self.t_arrived = self.now()
            elif self.now() - self.t_sent > self.t_limit:
                self.abort(f'no se alcanzó la pose de búsqueda {self.search_i + 1}')
            return
        if self.now() - self.t_arrived > self.dwell:    # 3) nada a la vista: siguiente pose
            self.search_i += 1
            self.t_sent = self.t_arrived = None

    def do_approach(self):
        age = self.feat_age()
        if age > self.lost_timeout:
            self.get_logger().warn('Objetivo perdido: vuelvo a buscar')
            self.stop()
            self.search_i, self.t_arrived, self.t_sent = 0, None, None
            self.to('SEARCH')
            return
        if age > self.feat_timeout:
            self.stop()
            self.get_logger().warn(f'Sin detección hace {age:.1f} s: detenido',
                                   throttle_duration_sec=1.0)
            return

        J, T_tool = self.arm.jacobian(self.q)
        T_wc = T_tool @ self.T_tc
        _, p_w, R_w = self.feat
        s = features(p_w, R_w, T_wc)
        if s is None:
            self.abort('el objetivo quedó detrás de la cámara')
            return
        dq, e, twist = ibvs_step(s, self.s_star, T_wc, T_tool, J, self.gains, self.q)
        self.send_dq(dq)
        self.diagnostics(p_w, twist, T_tool)

        ef = self.conv.update(e, s[2], self.dt_real, self.now())
        px = math.hypot(e[0], e[1]) * (self.f_px or 0.0)
        self.get_logger().info(
            f'APPROACH  e_xy={ef[0] * 1000:5.1f} mm ({px:4.0f} px)  e_Z={e[2] * 1000:+6.1f} mm  '
            f'e_θ={math.degrees(e[3]):+5.1f}°', throttle_duration_sec=0.5)

        if self.conv.ok(*self.tol):
            if self.t_ok is None:
                self.t_ok = self.now()
            if self.now() - self.t_ok >= self.hold:
                self.handoff(T_tool)
                return
        else:
            self.t_ok = None
        if self.conv.stalled(self.now(), *self.tol):
            self.get_logger().warn('El error dejó de bajar (ruido de detección) pero ya está dentro de '
                                   '2x la tolerancia: acepto el pre-agarre')
            self.handoff(T_tool)
            return
        if self.now() - self.t_phase > self.approach_timeout:
            self.abort(f'APPROACH sin converger en {self.approach_timeout:.0f} s '
                       f'(e_xy={ef[0] * 1000:.1f} mm, e_Z={ef[1] * 1000:.1f} mm, '
                       f'e_θ={math.degrees(ef[2]):.1f}°)')

    def diagnostics(self, p_w, twist, T_tool):
        """Cada ~1 s: frecuencia real del lazo, edad de la detección, cubo en 'world' (debe
        quedarse fijo) y velocidad del TCP comandada contra la medida."""
        d, t = self.diag, self.now()
        if d['T_prev'] is None:
            d['T_prev'] = (t, T_tool[:3, 3].copy())
            return
        t0, p0 = d['T_prev']
        if t - t0 < 1.0:
            return
        v_meas = (T_tool[:3, 3] - p0) / (t - t0)
        hz = 1.0 / np.mean(d['periods']) if d['periods'] else 0.0
        vc = twist[:3]
        self.get_logger().info(
            f'DIAG lazo {hz:4.1f} Hz | detección hace {self.feat_age():.2f} s '
            f'({d["n_feat"]} recibidas, {d["tf_fallback"]} sin TF en su sello) | '
            f'cubo world [{p_w[0]:.3f}, {p_w[1]:.3f}, {p_w[2]:.3f}] | '
            f'v_cmd [{vc[0]:+.3f}, {vc[1]:+.3f}, {vc[2]:+.3f}] | '
            f'v_med [{v_meas[0]:+.3f}, {v_meas[1]:+.3f}, {v_meas[2]:+.3f}] m/s')
        d['T_prev'] = (t, T_tool[:3, 3].copy())

    def handoff(self, T_tool):
        """Publica la pose del cubo promediando las detecciones de la ventana de convergencia."""
        self.stop()
        win = max(self.hold, 1.0)
        samples = [(p, R) for (t, p, R) in self.recent if self.now() - t <= win] or \
                  [(self.feat[1], self.feat[2])]
        P = np.array([p for p, _ in samples])
        yaws = np.array([math.atan2(R[1, 0], R[0, 0]) for _, R in samples])
        yaw = math.atan2(np.sin(4 * yaws).mean(), np.cos(4 * yaws).mean()) / 4.0
        c = np.median(P, axis=0) - np.array([0.0, 0.0, self.cube_h / 2.0])
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, c)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.handoff_pub.publish(msg)
        self.get_logger().info(
            f'Pre-agarre alcanzado en {self.now() - self.t_phase:.1f} s ({len(P)} detecciones) | cubo en '
            f'[{c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}], yaw {math.degrees(yaw):.1f}° | '
            f'TCP z={T_tool[2, 3]:.3f}')
        self.to('READY')


def main():
    rclpy.init()
    node = VisualServo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
