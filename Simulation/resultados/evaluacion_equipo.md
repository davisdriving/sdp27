# Evaluacion: equipo (balance.c)

| Escenario | En pie | Cae a (s) | Incl. rms (deg) | Incl. max (deg) | Error vel. (m/s) | Bateria media/max (A) | Fusible max | Corriente rueda max (A) | Energia (Wh) |
|---|---|---|---|---|---|---|---|---|---|
| nominal | 0/1 | 1.7 | 29.36 | 64.9 | 0.606 | 1.80 / 4.77 | 24 % | 2.93 (>2 A DC del L298N) | 0.035 |
| viento | 0/1 | 1.7 | 26.99 | 59.1 | 0.605 | 1.78 / 4.71 | 23 % | 2.79 (>2 A DC del L298N) | 0.035 |
| rafaga_frontal | 0/1 | 1.3 | 40.64 | 64.5 | 0.679 | 2.05 / 4.69 | 25 % | 2.79 (>2 A DC del L298N) | 0.030 |
| alfombra | 0/1 | 1.7 | 26.85 | 60.2 | 0.590 | 2.02 / 4.78 | 30 % | 3.45 (>3 A: fuera de la hoja del L298N) | 0.039 |
| piso_mojado | 0/1 | 1.6 | 28.51 | 60.2 | 0.649 | 1.91 / 4.78 | 25 % | 2.93 (>2 A DC del L298N) | 0.035 |
| pendiente_5 | 0/1 | 1.4 | 36.16 | 61.7 | 0.716 | 1.89 / 4.77 | 21 % | 2.88 (>2 A DC del L298N) | 0.029 |
| cables | 0/1 | 1.7 | 27.23 | 59.9 | 0.606 | 1.97 / 4.78 | 28 % | 3.15 (>3 A: fuera de la hoja del L298N) | 0.038 |
| umbral_puerta | 0/1 | 1.7 | 29.37 | 64.9 | 0.609 | 1.78 / 4.31 | 22 % | 2.40 (>2 A DC del L298N) | 0.034 |
| bateria_baja | 0/1 | 1.6 | 28.66 | 59.8 | 0.624 | 2.35 / 5.82 | 42 % | 3.14 (>3 A: fuera de la hoja del L298N) | 0.037 |
| imu_desalineada | 0/1 | 1.7 | 28.75 | 61.2 | 0.616 | 1.98 / 4.78 | 28 % | 3.26 (>3 A: fuera de la hoja del L298N) | 0.037 |
| latencia | 0/1 | 1.5 | 31.30 | 59.2 | 0.611 | 2.52 / 4.80 | 45 % | 5.40 (>3 A: fuera de la hoja del L298N) | 0.043 |
| can_perdidas | 0/1 | 1.7 | 27.49 | 59.5 | 0.611 | 1.83 / 4.78 | 24 % | 3.01 (>3 A: fuera de la hoja del L298N) | 0.035 |
| masa_mas_20 | 0/1 | 1.6 | 38.05 | 64.6 | 0.634 | 2.39 / 4.63 | 38 % | 2.13 (>2 A DC del L298N) | 0.043 |
| bateria_atras | 0/1 | 1.7 | 29.61 | 63.4 | 0.620 | 1.92 / 4.76 | 27 % | 2.90 (>2 A DC del L298N) | 0.036 |
| juego_caja | 0/1 | 1.7 | 29.07 | 64.2 | 0.585 | 2.25 / 4.78 | 38 % | 3.75 (>3 A: fuera de la hoja del L298N) | 0.043 |
| empujones | 0/1 | 1.6 | 29.86 | 63.6 | 0.614 | 1.94 / 4.77 | 27 % | 2.95 (>2 A DC del L298N) | 0.036 |
