# Simulación del robot bípedo con ruedas – Team 27 (sdp27) · versión 2

Simulación en **MuJoCo** hecha para parecerse lo más posible al robot físico, para someterlo a condiciones adversas y **entrenar** sus ganancias.

**Novedades de la versión 2:**
- Usa las **masas de la tabla del equipo**. Lo que la tabla no tiene está marcado como estimado (ver §8).
- Los **motores** son los reales: dos RobStride 01 en las caderas y dos motorreductores CHIHAI CHR-GM37-520 50:1 en las ruedas (12 V o 24 V según la etiqueta: `rueda_version_V`). Las ruedas se manejan con un **L298N desde el riel de 24 V**, con caída de voltaje, límite de corriente, **juego (backlash)** y fricción de la caja.
- La **energía** está modelada: batería NEXUS 10S (Samsung 50S) con su curva de voltaje y resistencia interna, el BMS que corta a 27 V y el **fusible de 2 A** del arnés, que se puede quemar.
- El controlador ya no ve la verdad, sino lo que miden los **sensores**: el BNO085 con ruido, retardo, desalineación y efecto de la aceleración; los encoders de 2200 cuentas del lado del motor (antes del juego); y el CAN de los RobStride con retardo y pérdidas.
- El **entorno** incluye aire, viento con ráfagas, 6 superficies, pendientes, cables, umbrales de puerta y empujones.
- Dos programas nuevos: **`evaluar.py`**, que arma una tabla con 16 condiciones adversas, y **`entrenar.py`**, que ajusta los números de `balance.h` para que el robot aguante esas condiciones.
- **El robot se controla solo con su firmware** (`balance.c` traducido a Python en `controllers.py`). No hay ningún controlador agregado.

---

## 1. Instalar (Mac, una sola vez)

Usa **Python 3.10 o más nuevo**. Si `python3 --version` dice 3.9 (como en tu Mac), usa `python3.13`. Abre Terminal en esta carpeta y corre:

```bash
python3.13 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python sim.py --check
```

`--check` simula 6 segundos con cada controlador y muestra la corriente de la batería y qué tan caliente está el fusible. Tiene que terminar con **TODO OK**. Si sale un error, copia todo el texto y pásaselo a Claude.

La próxima vez solo necesitas correr `source .venv/bin/activate`.

## 2. Verlo

| Comando | Qué hace |
|---|---|
| `mjpython sim.py --tour` | Ventana 3D con la prueba automática (~35 s): quieto y empujones |
| `mjpython sim.py` | Ventana 3D: el robot se equilibra; la tecla **7** lo empuja |
| `python sim.py --tour --record` | Sin ventana: graba `resultados/demo_equipo.mp4` y guarda las gráficas |
| `mjpython sim.py --escenario viento` | Con una condición adversa (lista en §4). Se combina con `--tour` o `--record` |
| `python sim.py --simple` | Visor normal de MuJoCo (no necesita mjpython) |
| `mjpython sim.py --ganancias resultados/ganancias_equipo.json --tour` | Con los números entrenados |

Opciones útiles: `--ideal` (sensores perfectos, para comparar) y `--set nombre=valor` (cambia cualquier valor de `config.py`).

Su firmware no maneja, no gira ni cambia de altura, así que no hay teclas para eso. Para empujar con el mouse: doble clic en el robot y Ctrl + clic derecho arrastrando.

En la esquina se ven la inclinación, la velocidad, el **voltaje y la corriente de la batería** y el **% de calentamiento del fusible** (al llegar a 100 % se quema y el robot se apaga).

Adelante es el lado de la **cara**. Las piernas quedan hacia atrás.

## 3. La prueba automática (`--tour`)

1. Quieto 5 s.
2. Empujón de 8 N hacia la cara y de 8 N hacia atrás.
3. Empujón de 15 N hacia la cara y de 15 N hacia atrás.
4. Empujón lateral de 8 N.
5. Quieto 5 s.

Los empujones duran 0.15 s. Sus fuerzas son entradas de prueba, no salen de ningún documento: se cambian en `sim.py`, clase `Tour`.

Las gráficas (`resultados/graficas_*.png`) muestran la inclinación (la verdadera y la que mide el IMU), la velocidad, los torques con el límite de cada motor, la corriente de la batería, el calentamiento del fusible, el voltaje y la trayectoria. Los datos completos quedan en `resultados/datos_*.csv`.

## 4. Condiciones adversas (`--escenario`, `evaluar.py`)

| Escenario | Qué cambia |
|---|---|
| `nominal` | Nada |
| `viento` | Viento lateral de 4 m/s con ráfagas |
| `rafaga_frontal` | Ráfagas de frente de hasta ~8 m/s |
| `alfombra` | Más resistencia a la rodadura |
| `piso_mojado` | μ = 0.25 |
| `pendiente_5` | Pendiente de 5° |
| `cables` | Cables de 8 mm en el camino |
| `umbral_puerta` | Escalón de 12 mm |
| `bateria_baja` | Batería al 10 % (menos voltaje, más corriente por el fusible) |
| `imu_desalineada` | IMU montada 2° torcida |
| `latencia` | IMU con 15 ms de retardo y CAN con 10 ms |
| `can_perdidas` | 2 % de los mensajes CAN se pierden |
| `masa_mas_20` | El robot real pesa 20 % más que lo que cree el controlador |
| `bateria_atras` | Batería 3 cm más atrás |
| `juego_caja` | Caja de la rueda con 3° de juego y el doble de fricción |
| `empujones` | Empujones de 10 N |

```bash
python evaluar.py                      # su balance.c tal cual, en los 18 escenarios
python evaluar.py --ganancias resultados/ganancias_equipo.json
python evaluar.py --set fusible_A=0    # sin fusible, para ver si el límite es el fusible
```

La tabla queda en `resultados/evaluacion_*.md` y `.csv`. Su firmware no maneja, así que en todos los escenarios el robot intenta quedarse quieto.

## 5. Entrenar (`entrenar.py`)

No es una red neuronal ni un controlador nuevo. Es una **optimización de los números de `balance.h`** con CMA-ES: `BAL_KP`, `BAL_KI`, `BAL_KD`, `WHEEL_KP`, `WHEEL_KI` y `HIP_KD_NM_S_PER_RAD`. La estructura de `balance.c` no cambia. Cada candidato se prueba en muchos episodios **aleatorios**: cada uno con otra superficie, otro viento, otra pendiente, empujones, obstáculos, masas distintas a las del CAD, otro estado de batería, otra desalineación y otro retardo del IMU, otro juego en la caja y motores ±15–20 % distintos. Así las ganancias quedan **robustas a lo que no sabemos con exactitud** (*domain randomization*). Cada tanto se validan siempre con los mismos escenarios, y se guardan las que mejor les va.

```bash
python entrenar.py --rapido            # prueba corta (~2-5 min) de que todo anda
python entrenar.py                     # entrenamiento completo, ~15-30 min
python entrenar.py --generaciones 60 --episodios 12     # más largo y más robusto
python entrenar.py --intensidad 0.5    # condiciones menos duras
```

Lo que penaliza: **caerse** (más si es temprano), **quemar el fusible o que corte el BMS**, inclinarse, consumir corriente de más en las ruedas (vibración) y alejarse de donde estaba.

**Resultados**, en `resultados/`:
- `ganancias_equipo.json`: para `sim.py --ganancias` y `evaluar.py --ganancias`.
- `ganancias_equipo.h`: los mismos `#define` de `balance.h` con los números nuevos, los anteriores al lado y una tabla de validación antes/después.
- `entrenamiento_equipo.png` / `.csv`: la curva de aprendizaje.

Ctrl+C corta el entrenamiento y guarda lo mejor que haya encontrado. Para seguir desde ahí: `--continuar resultados/ganancias_equipo.json`.

**Antes de cargarlas en el robot:** mírenlas con `sim.py --ganancias … --tour`. La primera prueba háganla con el robot **sostenido** o con las ruedas en el aire, y con la mano en el interruptor. La simulación se parece al robot, pero no es el robot: cuanto más midan (§9), más se parecerá.

## 6. El controlador: su `balance.c`

Con `controlador = "firmware_c"` (por defecto) la simulación **compila y corre su `balance.c` real** (`firmware_sil.py`): inclinación → PID (`BAL_KP/KI/KD`, límite `BAL_V_MAX`) → velocidad de rueda → PI (`WHEEL_KP/KI`, límite `WHEEL_DUTY_MAX`) → duty al L298N. Lo que hace `main.c` alrededor está copiado en Python: encoder de 2200 cuentas (solo la rueda A, la B está rota), corte a `BAL_FALL_RAD` (37°) con freno, caderas con el PD del RobStride (80 / 1, límite de 12 N·m).

**Armado y setpoint, como en el robot real (desde el MDR):** el robot se arma sostenido **nivelado** y balancea en `s=` grados desde ese nivel. La simulación lee el `setpoint_rad` de `main.c` (MDR: −0.08 rad = −4.58°). En la simulación + es hacia la cara; se supone que en el robot real −4.58° también es hacia la cara (`signo_real = -1` en `config.py`; si el robot real se inclina hacia atrás al balancear, poner +1). `error_armado_deg` simula que no estaba bien nivelado. `armado = "equilibrio"` vuelve al caso ideal (armado justo en el equilibrio, setpoint 0), que es lo que hacía la simulación antes.

Lo que **no** se simula de `main.c`: el pulso de prueba de dirección de ruedas, la espera de 5 s antes de soltar las ruedas y el timeout del IMU.

## 6b. Ruedas actuales o RobStride 05

`config.py` tiene los dos motores de rueda:

| | Actual: CHR-GM37-520 + L298N | Futuro: RobStride 05 |
|---|---|---|
| Cómo se activa | por defecto (`rueda_version_V` = 12 o 24, según la etiqueta) | `--set rueda_tipo=rs05` |
| Torque máximo | ~1.3 N·m (12 V) / ~0.8 N·m (24 V), limitado por el L298N | 5.5 N·m pico, 1.6 N·m nominal |
| Control | voltaje (PWM) por el L298N, PI de velocidad en el STM32 | torque o velocidad por CAN (modo MIT), igual que las caderas |
| Encoder | 2200 cuentas, detrás del juego de la caja | 14 bits absoluto en la salida, por CAN |
| Alimentación | riel de 24 V | directo de la batería (pasa por el fusible) |
| Fuente | hoja CHIHAI + PDR/MDR | hoja RobStride 05. La resistencia de fase es la de la EduLite 05 (la del RS05 estándar no está publicada) |

Su firmware todavía no maneja ruedas RS05. Para simularlas, la velocidad que da el PID de `balance.c` se manda al RS05 como velocidad en modo MIT, con la ganancia `rs05_rueda_kd` (valor supuesto). `entrenar.py` reemplaza el PI de rueda por esa ganancia.

Para comparar los dos con los mismos 18 escenarios:

```bash
python evaluar.py                          # ruedas actuales
python evaluar.py --set rueda_tipo=rs05    # RobStride 05
```

El CAD sigue teniendo el soporte del motor actual: con RS05 solo cambian la masa (191 g) y el motor, no la forma del soporte.

## 7. Lo que muestra la simulación

Estos números salen de los modelos de hardware y de un modelo plano del robot. **Confírmenlos en MuJoCo** con `python sim.py --check`, `python evaluar.py` y las gráficas.

1. **El fusible de 2 A es el límite más duro del robot.** Quieto, las dos caderas sostienen ~7 N·m cada una y gastan ~25–30 W solo en calor. Con la electrónica (9 W según el PDR), eso es ~1.7 A de la batería, y el fusible se estabiliza en ~37 % de su calentamiento. Agachado (0.12 m) son ~2.9 A: según el modelo, el fusible se quema en ~7 s (en ~3 s con la batería baja). Estos números dependen del torque de cadera, que todavía no coincide con sus mediciones.
2. **`BAL_KI` mínimo y deriva.** Como el lazo externo entrega *velocidad* de rueda, el término que endereza al robot es el integral: tiene que cumplir **BAL_KI > m·g·l / (I_ruedas + M·r² + m·l·r) ≈ 189** con este modelo (antes decía g / r ≈ 245: eso ignora la inercia de las ruedas y de los motores, y estaba mal). El 200 del MDR está justo arriba. Pero sin realimentación de velocidad y posición, cualquier diferencia entre `s=` y el equilibrio real se convierte en aceleración: el robot **se va rodando hacia adelante o hacia atrás** y se cae (0.1° de error → ~10 s; 1° → ~2 s). Es lo que le pasa al robot real. `firmware_propuesta/` agrega `BAL_VEL_K` y `BAL_POS_K` con las ganancias del MDR.
3. **Las ruedas están sobre-exigidas.** Un motor de 12 V alimentado con 21.4 V (duty 900 desde 24 V) puede pedir hasta ~4.4 A con la rueda frenada, más que los 2 A continuos y los 3 A pico del L298N (hoja de datos). `evaluar.py` marca cuando pasa.
4. **Caderas.** Para sostener el robot a 0.265 m hacen falta ~7 N·m por cadera (~8.8 N·m agachado), no los 16 N·m del cálculo de la presentación. Pero eso es **más que los 6 N·m nominales continuos del RS01**, así que los motores se calentarán si el robot pasa mucho tiempo parado. Además, con el Kd = 1 del firmware las piernas rebotan a ~3 Hz casi sin amortiguar. Un Kd más alto (`cadera_kd`, `HIP_KD_NM_S_PER_RAD`) lo amortigua; `entrenar.py` lo ajusta.
5. **Centro de masa.** Con la tabla de masas y la batería atrás, el CoM queda **~2.9 cm detrás del eje de las ruedas** (hacia las piernas) con el chasis nivelado. El equilibrio está con el chasis ~7° inclinado hacia la cara (depende mucho de dónde esté la batería). Si el firmware toma como cero del IMU el chasis nivelado, arranca con ese error. `balance.c` toma como cero la pose en la que se arma, así que hay que **armarlo sosteniéndolo en su punto de equilibrio**.
6. **Autonomía:** quieto consume ~60 W, así que los 180 Wh de la batería alcanzan para unas 2.5–3 h.

## 8. Qué tan real es el modelo (y de dónde sale cada número)

En `config.py` cada valor tiene su fuente: **[EQUIPO]** (tabla de masas y documentos del repo), **[FIRMWARE]** (`balance.h`, `motor.h`, etc.), **[DATASHEET]** o **[ESTIMADO]**.

| Parte | Valor en el modelo | Fuente |
|---|---|---|
| Piezas impresas, placas, RobStride (380 g), batería (750 g) | Tabla de Eleanor: **3.287 kg** | [EQUIPO] |
| Motores de rueda (2 × 152 g) | Hoja de datos CHR-GM37-520 | [DATASHEET] |
| Ruedas (2 × 55 g), electrónica (240 g) | No están en la tabla → total **3.941 kg** | [ESTIMADO] — pesar (`masa_total_medida`) |
| RobStride 01 | Kt 1.22 N·m/A rms, 0.58 Ω línea-línea, 315 rpm sin carga a 36 V, 6 N·m nominal, 17 N·m pico, fricción 0.61 N·m (0.5 A sin carga × Kt) | [DATASHEET RobStride] |
| Motor de rueda | CHIHAI CHR-GM37-520 / JGB37-520, 50:1, 11 PPR, ~152 g: 192 rpm sin carga, 105 rpm y 0.48 N·m nominal, 0.98 N·m bloqueado. Versión 12 V (0.16 A / 3.5 A) o 24 V (0.10 A / 2.5 A): el PDR dice 24 V, el MDR dice 12 V | [DATASHEET] + PDR — **confirmar con la etiqueta** |
| Juego de la caja (1.5°), inercia del rotor | no publicados | [ESTIMADO] — medir |
| L298N | caída típica 2.55 V a 1 A y 3.7 V a 2 A; **no limita corriente** (2 A DC, 3 A pico máx.) | [DATASHEET ST] |
| Riel de ruedas, PWM | 23.8 V medido; 5 kHz; duty máx. 900 | [EQUIPO], [FIRMWARE] |
| Batería NEXUS 10S1P | Samsung 50S, 5 Ah, 750 g, 229 × 25 × 72 mm, corte recomendado 27 V, 45 A continuos | [DATASHEET NEXUS] |
| Resistencia de la batería | 0.14 Ω = 10 × 14 mΩ (impedancia AC de la celda); BMS y cables suman más | [DATASHEET] + medir |
| Fusible | 2 A; la curva de fusión depende del tipo de fusible | [EQUIPO] + **falta el número de parte** |
| IMU BNO085 | Game Rotation Vector a **200 Hz**, retardo 3.7 ms, error estático 1.5°, dinámico 2.5°, deriva 0.5°/min | [FIRMWARE], [DATASHEET CEVA] |
| Ruido del IMU, error por aceleración | no publicados | [ESTIMADO] — medir 30 s quieto |
| Encoders | 11 PPR × 4 × 50 = 2200 cuentas | [FIRMWARE] |
| CAN | 1 Mbit/s; la respuesta del RobStride se usa en el ciclo siguiente (5 ms) | [FIRMWARE] |
| Superficies, viento, obstáculos | condiciones de prueba, no propiedades del robot | elegidos — ajustar a sus pruebas |

**Sobre las masas:** las piezas impresas de la tabla valen exactamente *volumen × 1.0 g/cm³*. Esa es la densidad que SolidWorks usa cuando no se le asigna material, no el peso real con su relleno. Pesen una pieza (por ejemplo, la placa base) para confirmarlo.

## 9. Qué medir para que se parezca más (en orden de importancia)

1. **Pesar el robot entero y cada parte** con una balanza de cocina. Lo más importante: motores de rueda, ruedas, electrónica y placa base.
2. **Motor de rueda:** modelo exacto o, si no, si es la versión de **12 V o de 24 V** (`rueda_version_V`); si se mide, velocidad sin carga y corriente bloqueada (`rueda_vel_sin_carga`, `rueda_corriente_bloqueo`).
3. **Juego de la caja:** cuánto gira la rueda sin que gire el motor, en grados (`rueda_juego_grados`).
4. **Fricción de la rueda en su piso:** pongan el robot sobre una tabla e inclínenla hasta que resbale; μ = tan(ángulo).
5. **Voltaje y corriente de la batería** con el robot parado (para confirmar los ~1.6 A).
6. **Posición real de la batería y de la electrónica** (`bateria_x`, `electronica_x`, …).

Cambien el valor en `config.py`, o pruébenlo antes con `--set`:

```bash
python evaluar.py --set masa_motor_rueda=0.21 --set rueda_juego_grados=3
```

**Mañana, al pesar el robot:** poner el peso en `masa_total_medida` (en kg) en `config.py`, o probarlo con `--set masa_total_medida=3.8`. `python sim.py --check` imprime además el torque de cadera que pide el modelo para cada altura, para compararlo con sus mediciones.

## 10. Archivos

```
sim.py            visor, demostración, grabación y gráficas
robot.py          el robot simulado: MuJoCo + hardware + sensores + entorno + controlador
hardware.py       batería, BMS, fusible, RobStride 01, motor de rueda + L298N (con juego)
sensors.py        BNO085, encoders y CAN: lo que el STM32 realmente ve
environment.py    superficies, aire/viento, pendientes, obstáculos, empujones y los 18 escenarios
controllers.py    su balance.c traducido (el único controlador)
evaluar.py        tabla con todos los escenarios
entrenar.py       entrenamiento de ganancias (CMA-ES + escenarios aleatorios)
episodios.py      corre episodios en paralelo (lo usan evaluar y entrenar)
model_builder.py  genera sdp27.xml a partir de los STL y config.py
config.py         todos los parámetros, con su fuente
meshes/           STL de Eleanor (incluye Hip_Motor_Case)
```
