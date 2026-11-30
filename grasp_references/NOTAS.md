# Referencias de agarre (myCobot 280 real + gripper MG996R)

Imágenes de /guayabas/debug_image (640x480) con el brazo QUIETO en (casi) la misma pose.
La pinza tapa la parte de abajo de la imagen; a la altura de agarre la guayaba se ve ENTRE las puntas.
Gripper abierto (110° = 90 mm). Guayaba ovalada (~50 mm el lado angosto, medido por el usuario);
las pinzas cierran izquierda-derecha en la imagen, por el lado angosto.

## agarre_bueno_z88.jpg — BUENA posición para agarrar (confirmada por el usuario, 2026-11-27)
- Brazo (get_coords): [165.4, -83.9, 88.4, -174.94, 7.52, 26.51]
- Ángulos:            [-6.94, -34.62, -117.59, 53.17, 0.08, -123.13]
- Caja guayaba: [296, 160, 478, 454] -> centro (387, 307) px, 182 x 294 px, completa entre las puntas
- Es la meta del nodo: meta_agarre = [387, 307]. z_agarre_ref = 98 (a 88 las pinzas rozaban la mesa; +1 cm, 2026-11-27).

## agarre_regular_z89.jpg — "medio puede que la agarre" (según el usuario)
- Brazo: [165.9, -83.9, 89.1, -175.16, 7.03, 26.47]
- Caja: [277, 83, 470, 412] -> centro (373, 247) px, 193 x 329 px
- Unos 60 px más arriba en la imagen que la buena (≈ 1.5-2 cm más lejos de la base).
  (Yo la había tomado por buena por error.)

## agarre_bueno2_z89.jpg — también BUENA (confirmada por el usuario, 2026-11-27)
- Brazo: [165.9, -83.9, 89.1, -175.16, 7.03, 26.47]
- Caja: [273, 201, 449, 477] -> centro (361, 339) px, 176 x 276 px, cortada por el borde de abajo
  (el centro real está algo más abajo que el de la caja).
- Está a ~41 px de agarre_bueno_z88 (26 px a la izquierda, 32 px más abajo): la zona buena no es un
  solo punto, cabe ~20-40 px de tolerancia. La meta del nodo sigue siendo la de agarre_bueno_z88
  porque ahí la caja está completa (centro confiable).

## Orientación imagen <-> brazo (de la calibración, cámara mirando abajo)
- Mover el brazo +X  -> la guayaba baja en la imagen (+v)  (dv/dx ~ +2.0 px/mm a z=200)
- Mover el brazo +Y  -> la guayaba va a la derecha (+u)    (du/dy ~ +2.4 px/mm a z=200)
- Arriba en la imagen = lejos de la base (+X). La pinza está en -X respecto a la lente.
