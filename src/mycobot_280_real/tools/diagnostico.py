from pymycobot import MyCobot280
import pymycobot, time

mc = MyCobot280('/dev/ttyACM0', 115200, debug=True)
time.sleep(3)

def probar(nombre, metodo, *args):
    try:
        print(f"{nombre:22}:", getattr(mc, metodo)(*args))
    except Exception as e:
        print(f"{nombre:22}: ERROR {e}")

print("pymycobot versión     :", pymycobot.__version__)
probar("Versión firmware",    "get_system_version")
probar("Versión Basic",       "get_basic_version")
probar("Modo libre",          "is_free_mode")
probar("Voltajes servos",     "get_servo_voltages")
probar("Temperaturas servos", "get_servo_temps")
probar("Servo 1 activo",      "is_servo_enable", 1)

probar("Quitar modo libre",   "set_free_mode", 0)
time.sleep(0.5)

print("\n--- Enviando movimiento ---")
mc.send_angles([75.25, 64.86, -84.19, -58.18, 84.46, -134.38], 20)   # solo cambia J1
time.sleep(4)
print("Ángulos:", mc.get_angles())

mc = MyCobot280('/dev/ttyACM0', 115200)
time.sleep(3)
print("Voltajes:", mc.get_servo_voltages())
