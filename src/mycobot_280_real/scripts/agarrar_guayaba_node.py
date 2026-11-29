#!/usr/bin/env python3
"""Agarra UNA guayaba con el gripper usando la cámara de la muñeca (cámara mirando abajo).

Reutiliza el seguimiento, la calibración y el centrado de acercar_guayaba_node.py y agrega:

  0. ZONA LIBRE: la pinza del gripper tapa la mitad de ABAJO de la imagen (desde el centro).
     Si la guayaba queda detrás, la caja se encoge o se pierde y todo sale mal. Por eso la
     guayaba se centra en `meta_vision` (justo arriba de la pinza), no en el centro de la imagen.
  1. TAMAÑO: la calibración mide cuántos px se mueve la guayaba por mm que se mueve el brazo
     (s = f/Zc, a la profundidad de la guayaba). Como el ancho de la caja es w = f*D/Zc,
     el diámetro real es  D = w / s  (mm), sin necesitar los intrínsecos de la cámara.
  2. ALTURA: al bajar por escalones el ancho crece como 1/distancia:  1/w = (z - c) / (f*D).
     Una recta 1/w vs z da `c` = la z del brazo a la que la LENTE quedaría a la altura del
     centro de la guayaba. Las puntas están `lente_a_puntas` (160 mm) debajo de la lente, así que
     las puntas quedan en el centro de la guayaba cuando z = c + 160.
     Mientras baja con visión cuida que las puntas queden `margen_vision` mm sobre la guayaba.
  3. XY: con la calibración se sabe cuántos mm hay de la guayaba al eje de la cámara (porque
     está en `meta_vision`, no en el centro); a eso se suma `camara_desde_centro` (vector del
     centro del efector a la lente, en el marco de la BASE, 60 mm) para poner el gripper encima.
  4. AGARRE FIRME SIN LASTIMAR: el MG996R no mide fuerza, así que se controla el apriete por
     apertura: cierra hasta (D - apriete_mm), con D medido. La tabla ángulo<->mm del gripper
     (`gripper_angulos`, `gripper_mm`) hay que medirla una vez con una regla/vernier.
     Baja las puntas `puntas_bajo_centro` mm debajo del centro (ecuador = zona más ancha y firme).
  5. AJUSTE FINO CON LA FOTO DE REFERENCIA (referencias_agarre/agarre_bueno_z88.jpg): baja a
     `z_agarre_ref` (+20 mm primero) y corrige XY hasta ver la guayaba en `meta_agarre`, justo
     entre las puntas, como en la foto buena. Si no lo logra, NO cierra.
  6. Levanta `altura_levantar` mm y se queda ahí.

Entradas: /guayabas/cajas (del guava_detector_node).  Salida: /gripper/angle (gripper_node).

Uso (SIN el venv: pymycobot está en el python del sistema). Antes, en otras terminales:
  ros2 launch mycobot_280_real guava_detection.launch.py
  ros2 launch mycobot_gripper gripper.launch.py
Luego, PRIMERA VEZ en modo prueba (hace todo y baja a la altura de agarre, pero NO cierra):
  ros2 run mycobot_280_real agarrar_guayaba_node.py --ros-args -p solo_prueba:=true
Y ya en serio:
  ros2 run mycobot_280_real agarrar_guayaba_node.py

Ctrl+C detiene el brazo (con torque, no se cae).
"""
import math
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Int32

from acercar_guayaba_node import AcercarGuayaba, MyCobot280


class AgarrarGuayaba(AcercarGuayaba):
    def __init__(self):
        super().__init__('agarrar_guayaba')
        P = self.declare_parameter
        # ---- geometría de la herramienta (mm) ----
        P('lente_a_puntas', 160.0)             # de la lente a las puntas, a lo largo del eje vertical
        P('camara_desde_centro', [60.0, 0.0])  # vector centro del efector -> lente, marco BASE (x, y)
        # ---- visión / bajada ----
        P('meta_vision', [320.0, 165.0])  # px donde se centra la guayaba (justo arriba de la pinza)
        P('pinza_v', 250.0)             # px: desde esta fila hacia abajo la pinza tapa la imagen
        P('borde_px', 10.0)             # deja de bajar si la guayaba se acercaría a esto del borde de arriba
        P('f_px', 550.0)                # focal aprox. (solo respaldo si el ajuste 1/w vs z falla)
        P('margen_vision', 30.0)        # mm mínimos entre las puntas y la parte de arriba de la guayaba
        P('rango_z_ajuste', 30.0)       # mm de diferencia de z para confiar en el ajuste
        P('subida_medicion', 50.0)      # mm que sube para medir la altura y la inclinación de la cámara
        P('usar_foe', True)             # usar el punto bajo la lente medido al subir (corrige inclinación)
        # ---- agarre ----
        P('puntas_bajo_centro', 8.0)    # mm que las puntas bajan del centro (ecuador) de la guayaba
        P('ajuste_z_mm', 0.0)           # suma a la z de agarre: negativo = bajar más (ej. -15)
        P('altura_aproximacion', 40.0)  # mm sobre la z de agarre donde para antes de bajar lento
        P('velocidad_agarre', 8)        # 0-100, para el último tramo
        P('z_min_agarre', 20.0)         # mm, nunca mandar el efector más abajo (seguridad)
        P('diametro_mm', 0.0)           # >0: usar este diámetro medido con regla en vez del estimado
        P('apriete_mm', 4.0)            # cierra a (diámetro - apriete): más = más firme y más presión
        P('cerrar_todo', True)          # True: cierra el gripper por completo (ignora apriete_mm)
        P('gripper_angulos', [11.0, 110.0])  # tabla del gripper: ángulos del servo ...
        P('gripper_mm', [0.0, 90.0])         # ... y separación entre puntas (mm): 90 mm abierto (medido)
        P('espera_gripper', 2.0)        # s para que el servo termine (la rampa del ESP32 es lenta)
        P('altura_levantar', 80.0)      # mm que sube con la guayaba
        P('solo_prueba', False)         # True: baja a la altura de agarre pero NO cierra
        # ---- referencia de agarre (referencias_agarre/agarre_bueno_z88.jpg) ----
        P('meta_agarre', [387.0, 307.0])  # px donde se ve la guayaba (entre las puntas) al agarrar bien
        P('z_agarre_ref', 98.0)         # mm, z de agarre: foto a 88, +10 porque rozaba la mesa
        P('usar_z_referencia', True)    # True: agarrar a z_agarre_ref (+ ajuste_z_mm); False: z estimada
        P('altura_ajuste_fino', 20.0)   # mm sobre la z de agarre donde hace la 1a corrección fina
        P('tolerancia_agarre_px', 20.0) # px de error aceptable respecto a meta_agarre (agarre_bueno2 está a 41 px)
        self.pub_gripper = self.create_publisher(Int32, '/gripper/angle', 10)
        self.muestras = []              # (z del brazo, ancho px) con la guayaba en meta_vision
        self.D = None                   # diámetro de la guayaba (mm)
        self.foe = None                 # pixel justo debajo de la lente (None = centro de la imagen)
        self.J_cal = None

    def elegir_inicial(self, cajas):
        if getattr(self, 'preferido', None):
            return min(cajas, key=lambda c: math.dist(c[:2], self.preferido))
        return super().elegir_inicial(cajas)

    def ajuste_fino(self, J, z, que):
        """Con el brazo en z, mueve XY hasta ver la guayaba en meta_agarre (como en la foto buena)."""
        ref = self.coords()
        ref[2:] = self.orient
        ref[2] = z
        if not self.ir_ok(ref, que):
            return None
        m = tuple(float(t) for t in self.p('meta_agarre'))
        self.objetivo, self.preferido = None, m       # volver a buscarla, la más cercana a la meta
        tol = self.p('tolerancia_px')
        self.set_parameters([Parameter('tolerancia_px', value=float(self.p('tolerancia_agarre_px')))])
        self.log(f'Ajuste fino a z={z:.0f} mm: llevar la guayaba a ({m[0]:.0f}, {m[1]:.0f}) px')
        ok = self.centrar(J, ref, meta=m)
        self.set_parameters([Parameter('tolerancia_px', value=float(tol))])
        self.preferido = None
        return ok

    def meta(self):
        return tuple(float(v) for v in self.p('meta_vision'))

    # ---------------- gripper ----------------
    def mm_a_angulo(self, mm):
        A = [float(a) for a in self.p('gripper_angulos')]
        M = [float(m) for m in self.p('gripper_mm')]
        pares = sorted(zip(M, A))
        mm = max(pares[0][0], min(pares[-1][0], mm))
        for (m0, a0), (m1, a1) in zip(pares, pares[1:]):
            if m0 <= mm <= m1:
                return a0 + (a1 - a0) * (mm - m0) / (m1 - m0 or 1)
        return pares[-1][1]

    def gripper(self, angulo, txt):
        self.log(f'Gripper: {txt} ({angulo:.0f}°)')
        self.pub_gripper.publish(Int32(data=int(round(angulo))))
        time.sleep(self.p('espera_gripper'))

    def abrir(self):
        A = [float(a) for a in self.p('gripper_angulos')]
        M = [float(m) for m in self.p('gripper_mm')]
        self.gripper(A[M.index(max(M))], 'abrir')

    # ---------------- estimación ----------------
    def ajuste(self):
        """Recta 1/w = a*z + b  ->  c = -b/a. Regresa c o None si no es confiable."""
        if len(self.muestras) < 2:
            return None
        zs = [m[0] for m in self.muestras]
        if max(zs) - min(zs) < self.p('rango_z_ajuste'):
            return None
        ys = [1.0 / m[1] for m in self.muestras]
        n = len(zs)
        zm, ym = sum(zs) / n, sum(ys) / n
        szz = sum((z - zm) ** 2 for z in zs)
        a = sum((z - zm) * (y - ym) for z, y in zip(zs, ys)) / szz
        if a <= 0:
            return None                     # el ancho no creció al bajar: ajuste inválido
        b = ym - a * zm
        c = -b / a
        f = 1.0 / (a * self.D)
        if not 150 < f < 3000:              # focal absurda -> no confiar
            self.get_logger().warn(f'Ajuste raro (f={f:.0f} px), uso f_px')
            return None
        return c

    def c_estimada(self):
        """z del brazo con la lente a la altura del centro de la guayaba."""
        c = self.ajuste()
        if c is not None:
            return c, 'ajuste'
        z, w = self.muestras[-1]
        return z - self.p('f_px') * self.D / w, 'f_px'

    def holgura(self, z):
        """mm entre las puntas y la parte de arriba de la guayaba si el brazo está en z."""
        c, _ = self.c_estimada()
        return (z - c) - self.p('lente_a_puntas') - self.D / 2

    def muestra(self):
        z = self.coords()[2]
        self.muestras.append((z, self.w_ult))
        self.log(f'  muestra z={z:.0f} mm, ancho={self.w_ult:.0f} px')

    def ir_ok(self, c, que):
        """Como ir(), pero regresa False (y avisa) si el brazo no llegó."""
        real = self.ir(c)
        if math.dist(real[:3], c[:3]) > 10:
            r = math.hypot(c[0], c[1])
            self.get_logger().error(
                f'No pude llegar a {que} {[round(v) for v in c[:3]]} (a {r:.0f} mm del eje de la base). '
                'Acerca la guayaba al robot y vuelve a intentar.')
            return False
        return True

    def medir_altura(self):
        """Sube `subida_medicion` mm, mide el ancho y regresa: 2 muestras -> ajuste 1/w vs z."""
        abajo = self.coords()
        z0 = abajo[2]
        arriba = list(abajo)
        arriba[2] = z0 + self.p('subida_medicion')
        self.log(f'Subiendo a z={arriba[2]:.0f} mm para medir la altura de la guayaba')
        real = self.ir(arriba)
        if real[2] - z0 < self.p('rango_z_ajuste'):
            self.get_logger().warn('No pude subir lo suficiente para medir la altura; uso f_px')
            self.ir(abajo)
            return
        c_ini = z0 - self.p('f_px') * self.D / self.w_ult        # solo para predecir dónde se verá
        u, v = self.objetivo
        p0, w0 = (u, v), self.w_ult
        cu, cv = self.p('ancho') / 2, self.p('alto') / 2
        r = max(z0 - c_ini, 1.0) / max(real[2] - c_ini, 1.0)
        self.objetivo = (cu + (u - cu) * r, cv + (v - cv) * r)
        obs = self.ver_guayaba()
        if obs is None:
            self.get_logger().warn('Perdí la guayaba al subir; uso f_px')
        else:
            self.muestra()
            self.calcular_foe(p0, w0, obs, real, abajo)
        self.ir(abajo)
        self.ver_guayaba()

    def calcular_foe(self, p0, w0, obs, real, abajo):
        """Pixel que está JUSTO DEBAJO de la lente (foco de expansión).

        Al subir/bajar la cámara en vertical, todo en la imagen se aleja/acerca de ese punto:
        p1 - F = r * (p0 - F), con r = w1 / w0. Si la cámara está algo inclinada, F no es el
        centro de la imagen; usarlo corrige el salto en XY hacia el gripper.
        """
        u1, v1, w1 = obs
        # quitar lo que se haya corrido el brazo en XY al subir
        J = self.J_cal
        e = w1 / self.w_cal
        mx, my = real[0] - abajo[0], real[1] - abajo[1]
        u1 -= (J[0][0] * mx + J[0][1] * my) * e
        v1 -= (J[1][0] * mx + J[1][1] * my) * e
        r = w1 / w0
        if abs(1 - r) < 0.06:
            self.get_logger().warn(f'La guayaba casi no cambió de tamaño al subir (r={r:.2f}); '
                                   'uso el centro de la imagen como punto bajo la lente')
            return
        fu = (u1 - r * p0[0]) / (1 - r)
        fv = (v1 - r * p0[1]) / (1 - r)
        W, H = self.p('ancho'), self.p('alto')
        self.log(f'Al subir la guayaba pasó de ({p0[0]:.0f}, {p0[1]:.0f}) a ({u1:.0f}, {v1:.0f}) px, '
                 f'tamaño x{r:.2f} -> punto bajo la lente ({fu:.0f}, {fv:.0f}) px '
                 f'(centro de imagen {W / 2:.0f}, {H / 2:.0f})')
        if not (-W / 2 < fu < 1.5 * W and -H / 2 < fv < 1.5 * H):
            self.get_logger().warn('Punto bajo la lente absurdo; uso el centro de la imagen')
            return
        if self.p('usar_foe'):
            self.foe = (fu, fv)

    def J_ahora(self, J):
        e = self.w_ult / self.w_cal
        return [[J[0][0] * e, J[0][1] * e], [J[1][0] * e, J[1][1] * e]]

    # ---------------- bajada con visión ----------------
    def bajar_con_vision(self, J, base):
        z_min = self.p('z_min')
        ref = list(base)
        self.muestra()
        self.medir_altura()
        c_l, metodo = self.c_estimada()
        self.log(f'Lente a la altura del centro de la guayaba con z={c_l:.0f} mm ({metodo})')
        h0 = self.holgura(self.coords()[2])
        if h0 < 0:
            self.get_logger().error(f'Desde el inicio las puntas quedarían {-h0:.0f} mm DENTRO de la '
                                    'guayaba (estimado con f_px): sube z_inicial')
            return False
        k = 0
        while True:
            c = self.coords()
            c[2:] = ref[2:]
            z_sig = max(c[2] - self.p('paso_bajada'), z_min)
            if z_sig >= c[2] - 1:
                self.log('Llegué a z_min con visión')
                return True
            h = self.holgura(z_sig)
            if h < self.p('margen_vision'):
                self.log(f'Si bajo a z={z_sig:.0f} las puntas quedarían a {h:.0f} mm de la '
                         f'guayaba: dejo de bajar con visión')
                return True
            # ¿cabe todavía la guayaba entre el borde de arriba y la meta?
            c_l, _ = self.c_estimada()
            w_sig = self.w_ult * max(c[2] - c_l, 1.0) / max(z_sig - c_l, 1.0)
            if w_sig / 2 > self.meta()[1] - self.p('borde_px'):
                self.log(f'Al bajar la guayaba mediría {w_sig:.0f} px y se saldría por arriba: '
                         'dejo de bajar con visión')
                return True
            if self.meta()[1] + w_sig / 2 > self.p('pinza_v'):
                self.log(f'Al bajar la guayaba mediría {w_sig:.0f} px y quedaría detrás de la pinza: '
                         'dejo de bajar con visión')
                return True
            k += 1
            c[2] = z_sig
            ref = list(c)
            self.log(f'Escalón {k}: bajando a z={z_sig:.0f} mm (holgura puntas {h:.0f} mm)')
            self.ir(c)
            if not self.centrar(J, ref, meta=self.meta()):
                return False
            self.muestra()

    # ---------------- principal ----------------
    def run(self):
        if self.count_subscribers('/gripper/angle') == 0:
            self.get_logger().error('Nadie escucha /gripper/angle: lanza (o relanza) '
                                    'gripper.launch.py de mycobot_gripper')
            return
        self.mc = MyCobot280(self.p('puerto'), self.p('baudios'))
        time.sleep(3)
        self.abrir()

        if self.p('ir_pose_inicial'):
            self.log('Yendo a la pose inicial')
            self.mc.send_angles([float(a) for a in self.p('angulos_inicial')], int(self.p('velocidad')))
            self.esperar(20.0)
            if self.p('z_inicial') > 0:
                c = self.coords()
                c[2] = max(self.p('z_inicial'), self.p('z_min'))
                self.log(f'Subiendo/bajando a z={c[2]:.0f} mm')
                self.ir(c)

        self.log('Buscando guayaba...')
        if self.ver_guayaba(timeout=self.p('timeout_deteccion')) is None:
            self.get_logger().error('No veo guayabas (¿corre guava_detection.launch.py?)')
            return
        base = self.coords()
        J = self.calibrar(base)
        if J is None:
            return
        self.J_cal = J
        s = math.sqrt(abs(J[0][0] * J[1][1] - J[0][1] * J[1][0]))       # px/mm en la guayaba

        mu, mv = self.meta()
        self.log(f'Llevando la guayaba a la zona libre de la imagen ({mu:.0f}, {mv:.0f}) px...')
        if not self.centrar(J, base, meta=self.meta()):
            return
        # Misma z que la calibración y ya sin la pinza enfrente: este ancho es el bueno.
        self.w_cal = self.w_ult
        d_est = self.w_cal / s
        max_ap = max(float(m) for m in self.p('gripper_mm'))
        self.log(f'Diámetro estimado por la cámara: {d_est:.0f} mm '
                 f'(caja {self.w_cal:.0f} px / {s:.2f} px/mm); apertura máx. del gripper {max_ap:.0f} mm')
        if self.p('diametro_mm') > 0:
            self.D = float(self.p('diametro_mm'))
            self.log(f'Uso diametro_mm = {self.D:.0f} mm (medido)')
        else:
            self.D = d_est
        if not 20 < self.D < 150:
            self.get_logger().error('Diámetro absurdo: revisa la calibración o usa -p diametro_mm:=<mm>')
            return
        if self.D > max_ap - 5:
            self.get_logger().error(
                f'Diámetro {self.D:.0f} mm > apertura del gripper {max_ap:.0f} mm - 5 de margen. '
                'Si no es cierto: mide la apertura real y ponla en gripper_mm, '
                'o pon el diámetro medido con -p diametro_mm:=<mm>')
            return

        if not self.bajar_con_vision(J, base):
            return

        # --- dónde agarrar ---
        c_lente, metodo = self.c_estimada()
        bajo = min(self.p('puntas_bajo_centro'), self.D / 2 - 5)
        z_est = c_lente + self.p('lente_a_puntas') - bajo
        z_ref = self.p('z_agarre_ref')
        self.log(f'Centro de la guayaba: lente a su altura con z={c_lente:.0f} mm ({metodo}); '
                 f'z de agarre estimada = {z_est:.0f} mm, de referencia = {z_ref:.0f} mm')
        z_agarre = (z_ref if self.p('usar_z_referencia') else z_est) + self.p('ajuste_z_mm')
        self.log(f'Uso z de agarre = {z_agarre:.0f} mm')
        if z_agarre < self.p('z_min_agarre'):
            self.get_logger().error(f'z de agarre {z_agarre:.0f} < z_min_agarre: no bajo')
            return

        # --- XY: de la guayaba (en meta_vision) al eje de la cámara, y de ahí al gripper ---
        u, v = self.objetivo
        Js = self.J_ahora(J)
        det = Js[0][0] * Js[1][1] - Js[0][1] * Js[1][0]
        F = self.foe or (self.p('ancho') / 2, self.p('alto') / 2)    # pixel justo bajo la lente
        eu, ev = F[0] - u, F[1] - v          # llevar la guayaba debajo de la lente
        cx = (eu * Js[1][1] - ev * Js[0][1]) / det
        cy = (ev * Js[0][0] - eu * Js[1][0]) / det
        ox, oy = [float(t) for t in self.p('camara_desde_centro')]
        self.log(f'Guayaba -> eje de la cámara: ({cx:+.0f}, {cy:+.0f}) mm; '
                 f'+ cámara -> gripper ({ox:+.0f}, {oy:+.0f}) mm')
        cur = self.coords()
        arriba = list(cur)
        arriba[2:] = base[2:]
        self.orient = list(base[2:])
        arriba[0] = cur[0] + cx + ox
        arriba[1] = cur[1] + cy + oy
        arriba[2] = cur[2]
        if not self.ir_ok(arriba, 'poner el gripper sobre la guayaba en'):
            return

        # --- bajar a la aproximación y luego lento a la z de agarre ---
        aprox = list(arriba)
        aprox[2] = min(max(z_agarre + self.p('altura_aproximacion'), self.p('z_min_agarre')), arriba[2])
        self.log(f'Bajando a la aproximación z={aprox[2]:.0f} mm')
        if not self.ir_ok(aprox, 'la aproximación'):
            return

        # --- ajuste fino con la foto de referencia: primero un poco arriba, luego a la z de agarre ---
        v_norm = self.p('velocidad')
        self.set_parameters([Parameter('velocidad', value=int(self.p('velocidad_agarre')))])
        try:
            z_fino = min(z_agarre + self.p('altura_ajuste_fino'), aprox[2])
            ok1 = self.ajuste_fino(J, z_fino, 'la altura de ajuste fino')
            if ok1 is None:
                return
            self.log(f'Bajando lento a la z de agarre {z_agarre:.0f} mm')
            ok2 = self.ajuste_fino(J, z_agarre, 'la z de agarre')
            if ok2 is None:
                return
        finally:
            self.set_parameters([Parameter('velocidad', value=int(v_norm))])
        if not ok2:
            self.get_logger().error('No logré ver la guayaba en la posición de agarre de la foto de '
                                    'referencia: NO cierro el gripper')
            return
        abajo = self.coords()
        if self.p('solo_prueba'):
            self.log(f'solo_prueba: estoy a la altura de agarre en {[round(t) for t in abajo[:3]]} y NO '
                     'cierro. ¿Se ve como agarre_bueno_z88.jpg? Altura -> ajuste_z_mm.')
            return

        # --- cerrar y levantar ---
        if self.p('cerrar_todo'):
            ancho_obj = min(float(m) for m in self.p('gripper_mm'))
            self.gripper(self.mm_a_angulo(ancho_obj), 'cerrar por completo')
        else:
            ancho_obj = max(0.0, self.D - self.p('apriete_mm'))
            self.gripper(self.mm_a_angulo(ancho_obj), f'cerrar a {ancho_obj:.0f} mm '
                         f'(diámetro {self.D:.0f} - apriete {self.p("apriete_mm"):.0f})')
        arriba2 = list(abajo)
        arriba2[2] = z_agarre + self.p('altura_levantar')
        self.log('Levantando')
        self.ir(arriba2)
        self.log(f'Listo. Guayaba agarrada en {self.coords()}')


def main():
    rclpy.init()
    node = AgarrarGuayaba()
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
            ex.shutdown()
            hilo.join(timeout=2.0)
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
