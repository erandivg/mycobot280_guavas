from pymycobot import MyCobot280
import time

mc = MyCobot280('/dev/ttyACM0', 115200, debug=True)  # debug muestra los bytes enviados/recibidos
time.sleep(3)                                          # espera a que arranque la placa

for i in range(5):
    print(f"Intento {i+1}:",
          "conectado =", mc.is_controller_connected(),
          "| ángulos =", mc.get_angles())
    time.sleep(1)
