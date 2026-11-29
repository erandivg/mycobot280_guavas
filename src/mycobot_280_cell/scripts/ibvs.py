"""Servo visual basado en imagen (IBVS) para la aproximación cenital (solo numpy).

Características (frame óptico de la cámara, z hacia adelante):
    s = (x, y, Z, θ)
    x = X/Z, y = Y/Z   centroide normalizado de la cara superior del cubo
    Z                  profundidad de esa cara
    θ                  orientación del cuadrado alrededor del eje óptico, en [-45°, 45°)
Meta:  s* = (x*, y*, Z*, θ*), de goal_features()
    En el myCobot la cámara va a un costado del gripper (32 mm del eje de los dedos), así
    que la meta NO es el centro de la imagen: es donde se ve la cara superior del cubo
    cuando gripper_tcp está justo encima, a d_pre de ella, con los dedos perpendiculares a
    dos caras. Se calcula con la transformada gripper_tcp -> cámara (TF).

Se controlan 4 grados de libertad de la cámara, u = (v_x, v_y, v_z, ω_z). Roll y pitch
los mantiene cenitales un lazo de orientación aparte. Matriz de interacción reducida
(punto + profundidad + ángulo de un objeto plano paralelo a la imagen):

        | -1/Z    0    x/Z    y |
    L = |   0   -1/Z   y/Z   -x |        ṡ = L u
        |   0     0    -1     0 |
        |   0     0     0    -1 |

det L = 1/Z² ≠ 0, así que u = -λ L⁻¹ (s - s*) da ė = -λ e (convergencia exponencial
desacoplada de cada característica, mientras no saturen las velocidades).
"""
import math

import numpy as np

from mycobot_kin import dls, rot_z


def wrap90(a):
    """Ángulo en [-π/4, π/4) (simetría de 90° del cuadrado)."""
    return (a + math.pi / 4) % (math.pi / 2) - math.pi / 4


def features(p_w, R_obj_w, T_wc):
    """Proyecta el objetivo (centro de la cara superior y su orientación, en 'world')
    a la cámara en la pose T_wc. Devuelve s = (x, y, Z, θ) o None si queda detrás."""
    R_cw = T_wc[:3, :3].T
    p_c = R_cw @ (np.asarray(p_w) - T_wc[:3, 3])
    if p_c[2] <= 1e-3:
        return None
    R_oc = R_cw @ R_obj_w
    theta = wrap90(math.atan2(R_oc[1, 0], R_oc[0, 0]))
    return np.array([p_c[0] / p_c[2], p_c[1] / p_c[2], p_c[2], theta])


def lift(p_c, theta_c, T_wc):
    """Inverso de features(): de (punto, ángulo) en la cámara a 'world'."""
    p_w = T_wc[:3, :3] @ np.asarray(p_c) + T_wc[:3, 3]
    R_obj_w = T_wc[:3, :3] @ rot_z(theta_c)
    return p_w, R_obj_w


def goal_features(T_tc, d_pre):
    """s* = características de la cara superior cuando está sobre el eje de aproximación de la
    herramienta (z de gripper_tcp), a d_pre de ella, con las aristas paralelas a los ejes x/y
    de la herramienta (los dedos cierran a lo largo de y: quedan perpendiculares a dos caras).
    T_tc = pose de la cámara (frame óptico) en el frame de la herramienta."""
    T_wc = T_tc                                # la herramienta como 'world'
    return features(np.array([0.0, 0.0, d_pre]), np.eye(3), T_wc)


def interaction(s):
    x, y, Z, _ = s
    return np.array([[-1.0 / Z, 0.0, x / Z, y],
                     [0.0, -1.0 / Z, y / Z, -x],
                     [0.0, 0.0, -1.0, 0.0],
                     [0.0, 0.0, 0.0, -1.0]])


def ibvs_step(s, s_star, T_wc, T_tool, J, gains, q=None):
    """Un ciclo de control. Devuelve (dq, e, twist_tool).

    gains: dict con lam, vmax, wmax, ko, lam_dls, qdot_max, z_floor y opcionales
           r_gate (empieza a frenar el acercamiento), r_back (retrocede), v_back (m/s)
    """
    e = np.array([s[0] - s_star[0], s[1] - s_star[1], s[2] - s_star[2], wrap90(s[3] - s_star[3])])
    u = -gains['lam'] * np.linalg.solve(interaction(s), e)        # (vx, vy, vz, ωz) cámara

    # Mantener el objetivo en el campo visual: solo se acerca (vz > 0) cuando está cerca de su
    # meta en la imagen, y si se va hacia la orilla de la imagen, la cámara retrocede.
    r = math.hypot(e[0], e[1])                                    # distancia a la meta (normalizada)
    if u[2] > 0.0:
        u[2] *= float(np.clip(1.0 - r / gains.get('r_gate', 0.35), 0.0, 1.0))
    if math.hypot(s[0], s[1]) > gains.get('r_back', 0.70):
        u[2] = -gains.get('v_back', 0.03)

    v_c, w_cz = u[:3], u[3]
    n = np.linalg.norm(v_c)
    if n > gains['vmax']:
        v_c = v_c * gains['vmax'] / n
    w_cz = float(np.clip(w_cz, -gains['wmax'], gains['wmax']))

    R_wc, p_cam = T_wc[:3, :3], T_wc[:3, 3]
    v_w = R_wc @ v_c
    w_w = R_wc @ np.array([0.0, 0.0, w_cz])

    # Lazo de orientación: mantiene la herramienta (y la cámara) mirando hacia abajo
    z_tool = T_tool[:3, 2]
    w_w = w_w + gains['ko'] * np.cross(z_tool, np.array([0.0, 0.0, -1.0]))

    # Twist de la cámara -> twist en el origen de la herramienta (cuerpo rígido)
    p_tool = T_tool[:3, 3]
    v_tool = v_w + np.cross(w_w, p_tool - p_cam)
    if p_tool[2] < gains['z_floor'] and v_tool[2] < 0.0:            # no bajar del piso de seguridad
        v_tool[2] = 0.0

    twist = np.concatenate([v_tool, w_w])
    return dls(J, twist, gains['lam_dls'], gains['qdot_max'], q), e, twist


class ConvergenceFilter:
    """Decide la convergencia con el error FILTRADO CON SIGNO (EMA del vector), para que el
    ruido de detección se promedie a cero en lugar de acumularse.

    Métricas (sobre el vector filtrado): lateral = ‖(x, y)‖·Z (m), |Z - Z*| (m), |θ| (rad).
    Además registra si el error dejó de mejorar (estancamiento), para aceptar una pose
    "suficientemente buena" cuando el ruido no deja bajar más."""

    def __init__(self, tau=0.5):
        self.tau = tau
        self.reset()

    def reset(self):
        self.ev, self.m = None, None
        self.best, self.t_best = None, None

    def update(self, e, Z, dt, t=None):
        v = np.array([e[0] * Z, e[1] * Z, e[2], e[3]])
        a = min(1.0, dt / self.tau)
        self.ev = v if self.ev is None else self.ev + a * (v - self.ev)
        self.m = np.array([math.hypot(self.ev[0], self.ev[1]), abs(self.ev[2]), abs(self.ev[3])])
        if t is not None:
            score = float(np.max(self.m / np.array([0.002, 0.005, math.radians(3.0)])))
            if self.best is None or score < 0.9 * self.best:        # mejora de al menos 10 %
                self.best, self.t_best = score, t
        return self.m

    def ok(self, tol_xy, tol_z, tol_yaw):
        return self.m is not None and self.m[0] < tol_xy and self.m[1] < tol_z and self.m[2] < tol_yaw

    def stalled(self, t, tol_xy, tol_z, tol_yaw, factor=2.0, wait=3.0):
        """Error dentro de `factor` veces la tolerancia y sin mejorar desde hace `wait` s."""
        return (self.t_best is not None and t - self.t_best > wait
                and self.ok(factor * tol_xy, factor * tol_z, factor * tol_yaw))
