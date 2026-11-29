#!/usr/bin/env python3
"""Acerca el myCobot 280 real a UNA guayaba que ve la cámara de la muñeca (cámara mirando abajo).

Pasos:
  1. Va a la pose inicial (cámara hacia abajo), baja a `z_inicial` y espera a ver guayabas.
  2. Elige UNA guayaba (la más cercana al centro de la imagen, o la de mayor confianza) y
     la sigue todo el tiempo: en cada paso predice dónde debe aparecer y descarta las que
     saltan más de `salto_max_px` (así no se cambia a la otra guayaba).
  3. Calibra cómo se mueve la imagen con el brazo (+X y +Y, `paso_calibracion` mm).
  4. Centra la guayaba moviendo solo XY (Z y orientación fijas).
  5. Baja `paso_bajada` mm, vuelve a centrar, y repite hasta que:
       - llega a `z_final` (nunca por debajo de `z_min`), o
       - la guayaba ocupa `frac_ancho_max` del ancho de la imagen, o
       - la pierde.
     La calibración se reescala con el tamaño de la caja (más cerca = más px por mm).

Entradas: /guayabas/cajas (std_msgs/Float32MultiArray, [x1,y1,x2,y2,conf]*N, del guava_detector_node)

Uso (SIN el venv activo: pymycobot está en el python del sistema). En otra terminal debe
estar corriendo guava_detection.launch.py:
  ros2 run mycobot_280_real acercar_guayaba_node.py
  ros2 run mycobot_280_real acercar_guayaba_node.py --ros-args -p z_final:=140.0 -p paso_bajada:=20.0

Ctrl+C detiene el brazo (se queda con torque, no se cae).
"""
import math
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from pymycobot import MyCobot280


class AcercarGuayaba(Node):
    def __init__(self, nombre='acercar_guayaba'):
        super().__init__(nombre)
        P = self.declare_parameter
        P('puerto', '/dev/ttyACM0')
        P('baudios', 115200)
        P('ir_pose_inicial', True)
        P('angulos_inicial', [0.0, 0.0, -60.0, -30.0, 0.0, 0.0])
        P('z_inicial', 200.0)          # mm; tras la pose inicial baja a esta Z (<=0 desactiva)
        P('velocidad', 15)             # 0-100
        P('ancho', 640)                # tamaño de la imagen del detector
        P('alto', 480)
        P('elegir', 'centro')          # 'centro' (más cercana al centro) o 'confianza'
        P('salto_max_px', 120.0)       # px; si la caja salta más que esto, no es la nuestra
        P('paso_calibracion', 15.0)    # mm de cada movimiento de prueba
        P('paso_max', 20.0)            # mm máximos por corrección en XY
        P('ganancia', 0.7)             # fracción del error corregida por paso
        P('tolerancia_px', 25.0)       # error aceptable al centro de la imagen
        P('max_iter', 12)              # correcciones máximas por centrado
        P('paso_bajada', 25.0)         # mm que baja en cada escalón
        P('z_final', 130.0)            # mm; Z objetivo final (se respeta z_min)
        P('z_min', 100.0)              # mm, altura mínima de la herramienta (seguridad)
        P('frac_ancho_max', 0.5)       # se detiene si la caja ocupa esta fracción del ancho
        P('timeout_deteccion', 10.0)   # s esperando ver una guayaba

        self.lock = threading.Lock()
        self.cajas = []                # [(cx, cy, w, h, conf)]
        self.t_cajas = 0.0
        self.objetivo = None           # centro (px) donde esperamos ver NUESTRA guayaba
        self.w_cal = None              # ancho (px) de la caja al calibrar
        self.w_ult = None              # último ancho (px) visto
        self.create_subscription(Float32MultiArray, '/guayabas/cajas', self.on_cajas, 10)

    def p(self, n):
        return self.get_parameter(n).value

    def log(self, m):
        self.get_logger().info(m)

    # ---------------- visión ----------------
    def on_cajas(self, msg):
        d = list(msg.data)
        cajas = [((d[i] + d[i + 2]) / 2, (d[i + 1] + d[i + 3]) / 2,
                  abs(d[i + 2] - d[i]), abs(d[i + 3] - d[i + 1]), d[i + 4])
                 for i in range(0, len(d) - 4, 5)]
        with self.lock:
            self.cajas, self.t_cajas = cajas, time.time()

    def elegir_inicial(self, cajas):
        if self.p('elegir') == 'confianza':
            return max(cajas, key=lambda c: c[4])
        cu, cv = self.p('ancho') / 2, self.p('alto') / 2
        return min(cajas, key=lambda c: math.dist(c[:2], (cu, cv)))

    def ver_guayaba(self, espera=1.0, timeout=3.0):
        """Promedia centro y ancho de NUESTRA guayaba durante `espera` s, con cuadros nuevos.

        La primera vez la elige (centro o confianza); luego, la más cercana a `self.objetivo`
        siempre que no salte más de `salto_max_px`. Regresa (u, v, w) en px o None.
        """
        t0 = time.time()
        pts, t_ult = [], t0
        while time.time() - t0 < max(espera, timeout) and (len(pts) < 3 or time.time() - t0 < espera):
            with self.lock:
                cajas, t = self.cajas, self.t_cajas
            if t > t_ult and cajas:
                t_ult = t
                if self.objetivo is None:
                    c = self.elegir_inicial(cajas)
                else:
                    c = min(cajas, key=lambda c: math.dist(c[:2], self.objetivo))
                    if math.dist(c[:2], self.objetivo) > self.p('salto_max_px'):
                        c = None                                  # es otra guayaba
                if c:
                    pts.append(c)
            time.sleep(0.03)
        if not pts:
            return None
        n = len(pts)
        u = sum(p[0] for p in pts) / n
        v = sum(p[1] for p in pts) / n
        w = sum(p[2] for p in pts) / n
        self.objetivo = (u, v)
        self.w_ult = w
        return u, v, w

    # ---------------- brazo ----------------
    def esperar(self, timeout=15.0):
        time.sleep(0.3)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.mc.is_moving() == 0:
                time.sleep(0.3)                     # que se asiente la imagen
                return True
            time.sleep(0.1)
        self.get_logger().warn('Timeout esperando el movimiento')
        return False

    def coords(self):
        for _ in range(5):
            c = self.mc.get_coords()
            if isinstance(c, list) and len(c) == 6:
                return c
            time.sleep(0.2)
        raise RuntimeError('No se pudieron leer las coordenadas')

    def ir(self, c):
        try:
            self.mc.send_coords([round(v, 1) for v in c], int(self.p('velocidad')), 1)
        except Exception as e:      # pymycobot rechaza coords fuera de sus límites (ej. |x| > 281 mm)
            self.get_logger().warn(f'pymycobot rechazó {[round(v, 1) for v in c[:3]]}: {e}')
            return self.coords()
        self.esperar()
        real = self.coords()
        if math.dist(real[:3], c[:3]) > 10:
            self.get_logger().warn(f'No llegó a {[round(v, 1) for v in c[:3]]} '
                                   f'(quedó en {real[:3]}): ¿fuera de alcance?')
        return real

    # ---------------- lógica ----------------
    def calibrar(self, base):
        """Jacobiano imagen/brazo: J[i][j] = d(px_i)/d(mm_j), i en (u, v), j en (x, y)."""
        d = self.p('paso_calibracion')
        obs0 = self.ver_guayaba()
        if obs0 is None:
            return None
        uv0 = obs0[:2]
        self.w_cal = obs0[2]
        b_real = self.coords()
        duv, dxy = [], []                  # desplazamientos en la imagen y REALES del brazo
        for eje in (0, 1):
            c = list(base)
            c[eje] += d
            real = self.ir(c)
            obs = self.ver_guayaba()
            self.ir(base)
            self.objetivo = uv0
            if obs is None:
                self.get_logger().error('Perdí la guayaba al calibrar (¿paso_calibracion muy grande?)')
                return None
            # el brazo no siempre se mueve lo que se le pide: usar lo que de verdad se movió
            mx, my = real[0] - b_real[0], real[1] - b_real[1]
            self.log(f'  paso {"XY"[eje]}: pedí {d:.0f} mm, se movió ({mx:+.1f}, {my:+.1f}) mm')
            dxy.append((mx, my))
            duv.append((obs[0] - uv0[0], obs[1] - uv0[1]))
        # J * M = U, con M = [[mx1, mx2], [my1, my2]] y U = [[du1, du2], [dv1, dv2]]
        (a, b), (cc, dd) = (dxy[0][0], dxy[1][0]), (dxy[0][1], dxy[1][1])
        detm = a * dd - b * cc
        if abs(detm) < 25:
            self.get_logger().error('El brazo casi no se movió al calibrar')
            return None
        inv = [[dd / detm, -b / detm], [-cc / detm, a / detm]]
        U = [[duv[0][0], duv[1][0]], [duv[0][1], duv[1][1]]]
        J = [[sum(U[i][k] * inv[k][j] for k in range(2)) for j in range(2)] for i in range(2)]
        det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
        self.log(f'Calibración (ancho caja {self.w_cal:.0f} px): du/dx={J[0][0]:.2f} '
                 f'du/dy={J[0][1]:.2f} dv/dx={J[1][0]:.2f} dv/dy={J[1][1]:.2f} px/mm')
        if abs(det) < 0.05:
            self.get_logger().error('La guayaba casi no se movió en la imagen: calibración inválida')
            return None
        return J

    def centrar(self, J, ref, meta=None):
        """Centra la guayaba moviendo solo X e Y; Z y orientación se fijan a las de `ref`.

        `meta` = (u, v) px donde se quiere la guayaba (por defecto el centro de la imagen).
        La calibración se escala con el ancho de la caja: más grande = más px por mm.
        """
        cu, cv = meta if meta else (self.p('ancho') / 2, self.p('alto') / 2)
        for i in range(int(self.p('max_iter'))):
            obs = self.ver_guayaba()
            if obs is None:
                self.get_logger().warn('Perdí la guayaba')
                return False
            u, v, w = obs
            escala = max(0.2, w / self.w_cal)
            Js = [[J[0][0] * escala, J[0][1] * escala], [J[1][0] * escala, J[1][1] * escala]]
            det = Js[0][0] * Js[1][1] - Js[0][1] * Js[1][0]
            eu, ev = u - cu, v - cv
            self.log(f'  [{i + 1}] guayaba en ({u:.0f}, {v:.0f}) px, ancho {w:.0f} px, '
                     f'error {math.hypot(eu, ev):.0f} px')
            if math.hypot(eu, ev) < self.p('tolerancia_px'):
                return True
            # resolver Js * [dx, dy] = -[eu, ev]
            dx = (-eu * Js[1][1] + ev * Js[0][1]) / det
            dy = (-ev * Js[0][0] + eu * Js[1][0]) / det
            g, m = self.p('ganancia'), self.p('paso_max')
            dx, dy = dx * g, dy * g
            n = math.hypot(dx, dy)
            if n > m:
                dx, dy = dx * m / n, dy * m / n
            # predecir dónde debe aparecer nuestra guayaba tras el movimiento
            self.objetivo = (u + Js[0][0] * dx + Js[0][1] * dy,
                             v + Js[1][0] * dx + Js[1][1] * dy)
            c = self.coords()
            c[2:] = ref[2:]                 # Z, rx, ry, rz fijos (no acumular deriva)
            c[0] += dx
            c[1] += dy
            self.ir(c)
        self.get_logger().warn('No logré centrarla en max_iter pasos')
        return False

    def acercarse(self, J, base):
        """Escalones: bajar `paso_bajada` y recentrar, hasta z_final o caja grande."""
        z_obj = max(self.p('z_final'), self.p('z_min'))
        w_max = self.p('frac_ancho_max') * self.p('ancho')
        ref = list(base)
        k = 0
        while True:
            c = self.coords()
            c[2:] = ref[2:]
            if c[2] <= z_obj + 1:
                self.log(f'Llegué a la altura final z={c[2]:.0f} mm')
                return True
            if self.w_ult is not None and self.w_ult >= w_max:
                self.log(f'La guayaba ya ocupa {self.w_ult:.0f} px de ancho (>= {w_max:.0f}): me detengo')
                return True
            k += 1
            z_ant = c[2]
            c[2] = max(c[2] - self.p('paso_bajada'), z_obj)
            ref = list(c)
            self.log(f'Escalón {k}: bajando de z={z_ant:.0f} a z={c[2]:.0f} mm')
            self.ir(c)
            if not self.centrar(J, ref):
                return False

    def run(self):
        self.mc = MyCobot280(self.p('puerto'), self.p('baudios'))
        time.sleep(3)
        if self.p('ir_pose_inicial'):
            self.log('Yendo a la pose inicial')
            self.mc.send_angles([float(a) for a in self.p('angulos_inicial')], int(self.p('velocidad')))
            self.esperar(20.0)
            z_ini = self.p('z_inicial')
            if z_ini > 0:
                c = self.coords()
                z_ant = c[2]
                c[2] = max(z_ini, self.p('z_min'))
                self.log(f'Bajando la pose inicial de z={z_ant:.0f} a z={c[2]:.0f} mm')
                self.ir(c)

        self.log('Buscando guayaba...')
        if self.ver_guayaba(timeout=self.p('timeout_deteccion')) is None:
            if self.count_publishers('/guayabas/cajas') == 0:
                self.get_logger().error(
                    'Nadie publica /guayabas/cajas: lanza (o relanza, si es de antes de este '
                    'nodo) guava_detection.launch.py')
            else:
                self.get_logger().error('El detector corre pero no ve guayabas')
            return
        with self.lock:
            n = len(self.cajas)
        self.log(f'Veo {n} guayaba(s); sigo la de ({self.objetivo[0]:.0f}, {self.objetivo[1]:.0f}) px '
                 f'(criterio: {self.p("elegir")})')

        base = self.coords()
        self.log(f'Coordenadas iniciales: {base}')

        J = self.calibrar(base)
        if J is None:
            return
        self.log('Centrando...')
        if not self.centrar(J, base):
            return
        self.acercarse(J, base)
        self.log(f'Listo. Quedó en {self.coords()}')


def main():
    rclpy.init()
    node = AcercarGuayaba()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    hilo = threading.Thread(target=ex.spin, daemon=True)
    hilo.start()
    try:
        node.run()
    except KeyboardInterrupt:
        if hasattr(node, 'mc'):
            node.mc.stop()
    finally:
        try:
            ex.shutdown()            # 1. detener el spin
            hilo.join(timeout=2.0)   # 2. esperar a que termine el hilo
            node.destroy_node()      # 3. ahora sí destruir el nodo
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
