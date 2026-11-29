#!/usr/bin/env python3
"""Extrae hasta N imagenes distintas (sin repetir) de cada bag en bags_guayabas.

Lee /camera/image/compressed directo del .db3 (sqlite), y elige los frames mas
diferentes entre si (muestreo del punto mas lejano sobre miniaturas en gris).
Descarta frames casi identicos a uno ya elegido (umbral MIN_DIFF).

Uso: .venv/bin/python extraer_imagenes_bags.py [carpeta_bags] [salida] [max_por_bag]
"""
import glob
import hashlib
import os
import sqlite3
import sys

import cv2
import numpy as np

BAGS_DIR = sys.argv[1] if len(sys.argv) > 1 else 'bags_guayabas'
OUT_DIR = sys.argv[2] if len(sys.argv) > 2 else 'imagenes_guayabas'
MAX_POR_BAG = int(sys.argv[3]) if len(sys.argv) > 3 else 15
MIN_DIFF = 6.0  # diferencia media de pixel (0-255) minima entre imagenes elegidas
TOPIC = '/camera/image/compressed'


def leer_frames(db3):
    con = sqlite3.connect(db3)
    tid = con.execute('SELECT id FROM topics WHERE name=?', (TOPIC,)).fetchone()[0]
    for ts, data in con.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (tid,)):
        i = data.find(b'\xff\xd8')
        if i >= 0:
            yield ts, bytes(data[i:])
    con.close()


def procesar_bag(bag_dir):
    db3 = sorted(glob.glob(os.path.join(bag_dir, '*.db3')))[0]
    jpgs, feats, vistos = [], [], set()
    for ts, jpg in leer_frames(db3):
        h = hashlib.md5(jpg).hexdigest()
        if h in vistos:  # bytes identicos
            continue
        vistos.add(h)
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        mini = cv2.resize(img, (64, 48), interpolation=cv2.INTER_AREA).astype(np.float32)
        jpgs.append((ts, jpg))
        feats.append(mini.ravel())
    if not feats:
        return []
    F = np.stack(feats)
    # Muestreo del punto mas lejano: empieza en el frame central
    elegidos = [len(F) // 2]
    dist = np.abs(F - F[elegidos[0]]).mean(axis=1)
    while len(elegidos) < MAX_POR_BAG:
        k = int(dist.argmax())
        if dist[k] < MIN_DIFF:
            break  # lo que queda es casi igual a algo ya elegido
        elegidos.append(k)
        dist = np.minimum(dist, np.abs(F - F[k]).mean(axis=1))
    return [jpgs[k] for k in sorted(elegidos)], len(F)


def main():
    for bag_dir in sorted(glob.glob(os.path.join(BAGS_DIR, '*/'))):
        nombre = os.path.basename(os.path.normpath(bag_dir))
        sel, total = procesar_bag(bag_dir)
        out = os.path.join(OUT_DIR, nombre)
        os.makedirs(out, exist_ok=True)
        for n, (ts, jpg) in enumerate(sel):
            with open(os.path.join(out, f'{nombre}_{n:02d}_{ts}.jpg'), 'wb') as f:
                f.write(jpg)
        print(f'{nombre}: {len(sel)} imagenes de {total} frames -> {out}')


if __name__ == '__main__':
    main()
