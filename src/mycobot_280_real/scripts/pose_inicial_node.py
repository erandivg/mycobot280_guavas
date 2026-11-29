#!/usr/bin/env python3
"""Lleva el myCobot 280 real a una pose inicial con la cámara mirando hacia abajo.

Uso (SIN el venv activo: pymycobot está en el python del sistema):
  ros2 run mycobot_280_real pose_inicial_node.py
  ros2 run mycobot_280_real pose_inicial_node.py --ros-args -p velocidad:=15 \
      -p angulos:="[0.0, 0.0, -60.0, -30.0, 0.0, 0.0]"

Pose por defecto [0, 0, -60, -30, 0, 0] (grados): J2+J3+J4 = -90 y J5 = 0, así que la
herramienta apunta vertical hacia abajo (comprobado con la FK del URDF), ~15 cm sobre la base.
Cualquier combinación con J2+J3+J4 = -90 y J5 = 0 también mira hacia abajo.

Manda la pose, espera a que el brazo termine y se cierra.
"""
import time

import rclpy
from rclpy.node import Node
from pymycobot import MyCobot280


class PoseInicial(Node):
    def __init__(self):
        super().__init__('pose_inicial')
        P = self.declare_parameter
        P('puerto', '/dev/ttyACM0')
        P('baudios', 115200)
        P('angulos', [0.0, 0.0, -60.0, -30.0, 0.0, 0.0])
        P('velocidad', 20)            # 0-100
        P('tolerancia', 2.0)          # grados, para dar por alcanzada la pose
        P('timeout', 20.0)            # s

    def p(self, name):
        return self.get_parameter(name).value

    def run(self):
        objetivo = [float(a) for a in self.p('angulos')]
        if len(objetivo) != 6:
            self.get_logger().error(f'angulos debe tener 6 valores, tiene {len(objetivo)}')
            return False

        mc = MyCobot280(self.p('puerto'), self.p('baudios'))
        time.sleep(3)                                  # la placa tarda en arrancar
        self.get_logger().info(f'Ángulos actuales: {self.leer(mc)}')
        self.get_logger().info(f'Moviendo a {objetivo} (vel {self.p("velocidad")})')
        mc.send_angles(objetivo, int(self.p('velocidad')))

        t0 = time.time()
        time.sleep(0.5)                                # deja que empiece a moverse
        while time.time() - t0 < self.p('timeout'):
            actual = self.leer(mc)
            if actual and max(abs(a - b) for a, b in zip(actual, objetivo)) < self.p('tolerancia'):
                self.get_logger().info(f'Pose inicial alcanzada: {actual}')
                return True
            time.sleep(0.2)
        self.get_logger().warn(f'Timeout: el brazo quedó en {self.leer(mc)}')
        return False

    @staticmethod
    def leer(mc):
        for _ in range(5):                             # a veces regresa -1 o []
            a = mc.get_angles()
            if isinstance(a, list) and len(a) == 6:
                return a
            time.sleep(0.1)
        return None


def main():
    rclpy.init()
    node = PoseInicial()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
