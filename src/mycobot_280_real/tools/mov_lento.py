from pymycobot import MyCobot280
import time

mc = MyCobot280('/dev/ttyACM0', 115200)
time.sleep(3)

print("Inicial:", mc.get_angles())

mc.send_angle(1, 75, 20)      # J1 (la base): de 85° a 75°, velocidad 20/100
time.sleep(3)
print("Después:", mc.get_angles())

mc.send_angle(1, 85, 20)      # regresa a su posición
time.sleep(3)
print("Final:", mc.get_angles())
