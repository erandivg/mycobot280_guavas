#!/usr/bin/env python3
"""
Diagnóstico del gripper MG996R en el ATOM del myCobot 280 M5 (sin multímetro).

Antes de correrlo, DETÉN gripper_node (Ctrl+C) para liberar el puerto.

Uso:  python3 diag_gripper.py /dev/ttyACM0
Necesitas: 1 cable dupont hembra-hembra (para unir G22 con G19).
"""
import sys
import time

try:
    from pymycobot import MyCobot280 as MyCobot
except ImportError:
    from pymycobot.mycobot import MyCobot

import pymycobot

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
PIN_OUT = 22   # pin de señal del servo
PIN_IN = 19    # pin para leer en la prueba de puente


def paso(titulo):
    print('\n' + '=' * 60 + f'\n{titulo}\n' + '=' * 60)


def safe(nombre, fn, *args):
    try:
        r = fn(*args)
        print(f'  {nombre}{args} -> {r}')
        return r
    except Exception as e:
        print(f'  {nombre}{args} -> ERROR: {e}')
        return None


def pregunta(txt):
    return input(f'  {txt} (s/n): ').strip().lower() == 's'


resumen = {}

# ------------------------------------------------------------------
paso('1. Conexión y versiones')
print(f'  pymycobot {getattr(pymycobot, "__version__", "?")}  puerto={PORT}')
mc = MyCobot(PORT, 115200)
time.sleep(0.5)
safe('is_controller_connected', mc.is_controller_connected)
ang = safe('get_angles', mc.get_angles)
for f in ('get_system_version', 'get_atom_version', 'get_basic_version'):
    if hasattr(mc, f):
        safe(f, getattr(mc, f))
resumen['atom_responde'] = bool(ang) and ang != -1
if not resumen['atom_responde']:
    print('  ⚠️  get_angles vacío: el ATOM no responde. Revisa firmware AtomMain/Transponder.')

# ------------------------------------------------------------------
paso(f'2. Prueba de puente G{PIN_OUT} -> G{PIN_IN}')
print(f'  a) DESCONECTA el cable de señal del servo.')
print(f'  b) Une G{PIN_OUT} con G{PIN_IN} con un cable dupont.')
input('  Enter cuando esté listo...')
safe('set_pin_mode', mc.set_pin_mode, PIN_OUT, 1)   # salida
safe('set_pin_mode', mc.set_pin_mode, PIN_IN, 0)    # entrada
aciertos = 0
for v in (1, 0, 1, 0, 1, 0):
    safe('set_digital_output', mc.set_digital_output, PIN_OUT, v)
    time.sleep(0.5)
    leido = safe('get_digital_input', mc.get_digital_input, PIN_IN)
    if leido == v:
        aciertos += 1
resumen['pin_ok'] = aciertos >= 5
print(f'\n  Aciertos: {aciertos}/6')
print('  ✅ El pin y el firmware responden.' if resumen['pin_ok']
      else '  ❌ El comando no llega al pin (firmware o número de pin).')
safe('set_digital_output', mc.set_digital_output, PIN_OUT, 0)

# ------------------------------------------------------------------
paso('3. PWM al servo (prueba de "sentir con la mano")')
print('  a) Quita el puente G22-G19.')
print('  b) Conecta de nuevo la señal del servo (naranja) a G22.')
input('  Enter cuando esté listo...')

resumen['escala'] = None
for escala in (255, 256, 1023, 100):
    d_ab = round(1.0 / 20 * escala)   # ~45°
    d_ce = round(2.0 / 20 * escala)   # ~135°
    print(f'\n  Escala {escala}: duty {d_ab} <-> {d_ce}')
    for _ in range(2):
        safe('set_pwm_output', mc.set_pwm_output, PIN_OUT, 50, d_ab); time.sleep(1.2)
        safe('set_pwm_output', mc.set_pwm_output, PIN_OUT, 50, d_ce); time.sleep(1.2)
    if pregunta('¿Se movió el servo?'):
        resumen['escala'] = escala
        break
    print('  Ahora gira suavemente el brazo del servo con los dedos.')
    if pregunta('¿Se siente DURO (resiste)?'):
        print('  -> Hay PWM y alimentación, pero el duty no es el correcto. Seguimos probando.')

# ------------------------------------------------------------------
if resumen['escala'] is None:
    paso('4. Otros pines del ATOM')
    for pin in (19, 23, 33):
        print(f'\n  Mueve el cable de señal a G{pin} y presiona Enter ("x" para saltar)')
        if input('  > ').strip().lower() == 'x':
            continue
        safe('set_pin_mode', mc.set_pin_mode, pin, 1)
        for _ in range(2):
            safe('set_pwm_output', mc.set_pwm_output, pin, 50, 13); time.sleep(1.2)
            safe('set_pwm_output', mc.set_pwm_output, pin, 50, 26); time.sleep(1.2)
        if pregunta(f'¿Se movió en G{pin}?'):
            resumen['pin_bueno'] = pin
            resumen['escala'] = 255
            break

# ------------------------------------------------------------------
paso('RESUMEN')
for k, v in resumen.items():
    print(f'  {k}: {v}')
if resumen.get('escala'):
    pin = resumen.get('pin_bueno', PIN_OUT)
    print(f'\n  ✅ Lanza gripper_node con:  -p pin:={pin} -p duty_scale:={resumen["escala"]}')
elif resumen.get('pin_ok'):
    print('\n  El pin funciona pero el PWM no mueve el servo:')
    print('  -> Firmware sin PWM en ese pin o servo sin alimentación. Actualiza AtomMain.')
else:
    print('\n  El pin no responde: actualiza AtomMain (myStudio) y repite.')
print('\nCopia toda la salida y mándamela.')
