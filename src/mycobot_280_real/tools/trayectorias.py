#!/usr/bin/env python3
"""Trayectorias de prueba para el myCobot 280 M5 (pymycobot 4.x).

Uso:
  python3 trayectorias.py puntos     # varias juntas a la vez, por waypoints (espacio articular)
  python3 trayectorias.py cuadrado   # cuadrado en el plano XY, línea recta (espacio cartesiano)
  python3 trayectorias.py circulo    # círculo en el plano XY (espacio cartesiano)
  python3 trayectorias.py seno       # J1 oscila de forma continua (comandos a 10 Hz)

Siempre: va primero a POSE_TRABAJO, hace la trayectoria y regresa a la pose donde empezó.
Ctrl+C detiene el brazo (lo deja con torque, no se cae).
"""
import math
import sys
import time

from pymycobot import MyCobot280

PUERTO = '/dev/ttyACM0'
VEL = 20                      # 0-100. Sube poco a poco cuando todo vaya bien

# Pose intermedia con el codo doblado, desde donde las trayectorias cartesianas son alcanzables.
# Pruébala primero sola y ajústala si queda muy cerca de la mesa.
POSE_TRABAJO = [0, -20, -60, -10, 0, 0]

LADO_MM = 40                  # lado del cuadrado
RADIO_MM = 30                 # radio del círculo
N_PUNTOS = 24                 # puntos del círculo


def esperar(mc, timeout=15.0):
    """Espera a que el brazo termine el movimiento (o se acabe el tiempo)."""
    time.sleep(0.3)                           # da tiempo a que empiece
    t0 = time.time()
    while time.time() - t0 < timeout:
        if mc.is_moving() == 0:
            return True
        time.sleep(0.1)
    print('  (timeout esperando el movimiento)')
    return False


def ir_angulos(mc, angulos, vel=VEL):
    mc.send_angles(angulos, vel)
    esperar(mc)
    print('  ángulos:', mc.get_angles())


def ir_coords(mc, coords, vel=VEL, lineal=True):
    mc.send_coords(coords, vel, 1 if lineal else 0)   # 1 = línea recta, 0 = interpolación articular
    esperar(mc)


def coords_actuales(mc):
    for _ in range(5):                        # a veces la primera lectura regresa -1 o []
        c = mc.get_coords()
        if isinstance(c, list) and len(c) == 6:
            return c
        time.sleep(0.2)
    raise RuntimeError('No se pudieron leer las coordenadas')


# ---------------- trayectorias ----------------
def puntos(mc):
    """Waypoints en espacio articular: todas las juntas llegan juntas a cada punto."""
    ruta = [
        [ 30, -20, -60, -10,  0,  0],
        [ 30, -10, -70,   0, 30,  0],
        [-30, -10, -70,   0, 30, 45],
        [-30, -20, -60, -10,  0,  0],
        POSE_TRABAJO,
    ]
    for i, p in enumerate(ruta, 1):
        print(f'Punto {i}/{len(ruta)}: {p}')
        ir_angulos(mc, p)


def cuadrado(mc):
    """Cuadrado en XY a altura constante, manteniendo la orientación de la herramienta."""
    x, y, z, rx, ry, rz = coords_actuales(mc)
    print('Centro:', [x, y, z])
    h = LADO_MM / 2
    esquinas = [(x + h, y + h), (x + h, y - h), (x - h, y - h), (x - h, y + h), (x + h, y + h)]
    for i, (xi, yi) in enumerate(esquinas, 1):
        print(f'Esquina {i}: x={xi:.1f}, y={yi:.1f}')
        ir_coords(mc, [xi, yi, z, rx, ry, rz])
    ir_coords(mc, [x, y, z, rx, ry, rz])


def circulo(mc):
    """Círculo en XY aproximado con N_PUNTOS segmentos rectos."""
    x, y, z, rx, ry, rz = coords_actuales(mc)
    print('Centro:', [x, y, z])
    for k in range(N_PUNTOS + 1):
        th = 2 * math.pi * k / N_PUNTOS
        xi, yi = x + RADIO_MM * math.cos(th), y + RADIO_MM * math.sin(th)
        mc.send_coords([xi, yi, z, rx, ry, rz], VEL, 1)
        esperar(mc, timeout=5)
    ir_coords(mc, [x, y, z, rx, ry, rz])


def seno(mc, amp=20, periodo=4.0, ciclos=2, hz=10):
    """J1 = J1_0 + amp*sin(2πt/T). Se mandan comandos seguidos sin esperar a que termine cada uno."""
    base = mc.get_angles()
    mc.set_fresh_mode(1)                      # 1 = cada comando nuevo reemplaza al anterior
    t0 = time.time()
    while (t := time.time() - t0) < ciclos * periodo:
        mc.send_angle(1, base[0] + amp * math.sin(2 * math.pi * t / periodo), 50)
        time.sleep(1 / hz)
    mc.set_fresh_mode(0)                      # de vuelta a modo cola (interpolación)
    ir_angulos(mc, base)


TRAYECTORIAS = {'puntos': puntos, 'cuadrado': cuadrado, 'circulo': circulo, 'seno': seno}


def main():
    nombre = sys.argv[1] if len(sys.argv) > 1 else 'puntos'
    if nombre not in TRAYECTORIAS:
        sys.exit(f'Opciones: {", ".join(TRAYECTORIAS)}')

    mc = MyCobot280(PUERTO, 115200)
    time.sleep(3)
    mc.power_on()
    inicio = mc.get_angles()
    print('Inicial:', inicio)

    try:
        print('-> Pose de trabajo')
        ir_angulos(mc, POSE_TRABAJO)
        print(f'-> Trayectoria: {nombre}')
        TRAYECTORIAS[nombre](mc)
        print('-> Regreso a la pose inicial')
        ir_angulos(mc, inicio)
    except KeyboardInterrupt:
        mc.stop()
        print('\nDetenido.')


if __name__ == '__main__':
    main()
