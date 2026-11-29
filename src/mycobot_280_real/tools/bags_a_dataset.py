#!/usr/bin/env python3
"""Extrae imágenes JPEG de rosbags (/camera/image/compressed) a un dataset sin imágenes repetidas.

Un cuadro se guarda solo si se ve distinto de TODOS los ya guardados: se comparan miniaturas
en gris de 32x24 (diferencia media absoluta, 0-255) y debe superar --umbral.
Con --max-por-bag N se eligen, de cada bag, las N imágenes más distintas entre sí y de las
ya guardadas (selección del punto más lejano), y se guardan en orden temporal.
Borrosas: se descartan antes de elegir los cuadros con nitidez (varianza del Laplaciano) menor que
--min-nitidez, o menor que --nitidez-relativa veces la del cuadro más nítido a ±15 cuadros (barrido
por mover la cámara). 0 desactiva cada filtro.
Los JPEG se copian tal cual (sin recomprimir), nombrados img_NNNN.jpg desde --inicio.

  python3 bags_a_dataset.py prueba01 prueba02 ... --salida dataset --inicio 321 [--umbral 15] [--max-por-bag 55]
  python3 bags_a_dataset.py ... --solo-contar      # prueba umbrales sin escribir nada
"""
import argparse
import io
import os
import sqlite3
import sys

import cv2
import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

TOPIC = '/camera/image/compressed'


def frames(bag_dir):
    db = sorted(f for f in os.listdir(bag_dir) if f.endswith('.db3'))
    for f in db:
        con = sqlite3.connect(os.path.join(bag_dir, f))
        rows = con.execute(
            'SELECT m.data FROM messages m JOIN topics t ON m.topic_id = t.id '
            'WHERE t.name = ? ORDER BY m.timestamp', (TOPIC,))
        for (data,) in rows:
            yield bytes(deserialize_message(data, CompressedImage).data)
        con.close()


def miniatura(jpeg):
    im = Image.open(io.BytesIO(jpeg)).convert('L').resize((32, 24), Image.BILINEAR)
    return np.asarray(im, dtype=np.float32)


def nitidez(jpeg):
    g = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
    return cv2.Laplacian(g, cv2.CV_64F).var()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--salida', default='dataset')
    ap.add_argument('--inicio', type=int, default=321)
    ap.add_argument('--umbral', type=float, default=15.0)
    ap.add_argument('--max-por-bag', type=int, default=0, help='0 = sin límite')
    ap.add_argument('--min-nitidez', type=float, default=150.0)
    ap.add_argument('--nitidez-relativa', type=float, default=0.5)
    ap.add_argument('--solo-contar', action='store_true')
    a = ap.parse_args()

    if not a.solo_contar:
        os.makedirs(a.salida, exist_ok=True)
    guardadas = []                    # miniaturas de lo ya guardado
    n = a.inicio
    for bag in a.bags:
        cuadros = list(frames(bag))
        total = len(cuadros)
        nit = np.array([nitidez(j) for j in cuadros])
        vecinos = np.array([nit[max(0, i - 15):i + 16].max() for i in range(total)])
        nitidos = (nit >= a.min_nitidez) & (nit >= a.nitidez_relativa * vecinos)
        cuadros = [(j, miniatura(j)) for j, ok in zip(cuadros, nitidos) if ok]
        utiles = len(cuadros)
        tope = a.max_por_bag or utiles
        if guardadas:   # distancia de cada cuadro a la imagen guardada más parecida
            dist = np.array([min(np.abs(t - g).mean() for g in guardadas) for _, t in cuadros])
        else:
            dist = np.full(utiles, np.inf)
        elegidos = []
        if a.max_por_bag:
            # Punto más lejano: cada vez el cuadro más distinto de todo lo ya elegido
            if not guardadas and utiles:
                elegidos.append(0)
                dist = np.minimum(dist, [np.abs(t - cuadros[0][1]).mean() for _, t in cuadros])
            while len(elegidos) < tope and utiles:
                i = int(np.argmax(dist))
                if dist[i] < a.umbral:
                    break
                elegidos.append(i)
                dist = np.minimum(dist, [np.abs(t - cuadros[i][1]).mean() for _, t in cuadros])
            elegidos.sort()
        else:
            for i, (_, t) in enumerate(cuadros):   # en orden, contra todo lo guardado
                if dist[i] >= a.umbral:
                    elegidos.append(i)
                    dist = np.minimum(dist, [np.abs(u - t).mean() for _, u in cuadros])
        nuevas = 0
        for i in elegidos:
            jpeg, t = cuadros[i]
            guardadas.append(t)
            nuevas += 1
            if not a.solo_contar:
                ruta = os.path.join(a.salida, f'img_{n:04d}.jpg')
                if os.path.exists(ruta):
                    sys.exit(f'{ruta} ya existe; no sobrescribo')
                with open(ruta, 'wb') as f:
                    f.write(jpeg)
            n += 1
        print(f'{bag}: {nuevas} de {total} cuadros ({total - utiles} descartados por borrosos)')
    print(f'Total: {len(guardadas)} imágenes'
          + ('' if a.solo_contar else f' -> img_{a.inicio:04d}.jpg ... img_{n - 1:04d}.jpg en {a.salida}/'))


if __name__ == '__main__':
    main()
