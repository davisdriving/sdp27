"""
config.py - TODOS los parametros del robot del Team 27 (prototipo actual, MDR dic 2026).

Edita los numeros de este archivo (o pasalos por linea de comandos con
--set nombre=valor) y vuelve a correr sim.py: el modelo se regenera solo.

Unidades: metros, kilogramos, segundos, radianes, newton-metro, voltios, amperes.

Fuente de cada valor:
  [EQUIPO]   tabla de masas de Eleanor / repo / MDR
  [FIRMWARE] firmware/wheel_hip_imu_fused (main, 29 nov) o robstride_can_imu_wheels
  [DATASHEET] hoja de datos del fabricante
  [ESTIMADO] supuesto razonable: MEDIRLO en el robot real

Ejes del robot: x = adelante (hacia la cara), y = izquierda, z = arriba.
Origen = centro de la cara superior de la placa base.
"""

CONFIG = {
    # ==================================================================
    # MASAS (kg)
    # ==================================================================
    # [EQUIPO] Tabla de Eleanor. Ojo: son volumen del CAD x 1.0 g/cm3 (la densidad
    # que SolidWorks usa cuando el material no esta asignado). El PLA solido es
    # 1.24 g/cm3; con relleno, una pieza impresa real suele quedar entre 0.6 y 1.0.
    "masa_femur_motor": 0.05967,     # x2
    "masa_femur_libre": 0.05742,     # x2
    "masa_tibia": 0.06047,           # x2
    "masa_caja_motor": 0.05369,      # Hip_Motor_Case, x2
    "masa_motor_cadera": 0.380,      # RobStride 01, x2 [DATASHEET 380 g]
    "masa_bateria": 0.750,           # NEXUS 10S1P [DATASHEET: el vendedor indica 750 g]
    "masa_panel_lateral": 0.18269,   # x2
    "masa_placa_frontal": 0.17509,
    "masa_placa_trasera": 0.15947,
    "masa_placa_base": 0.46438,
    "masa_tornilleria": 0.150,       # 6 rodamientos, 6 tornillos, 6 insertos, 6 tuercas, 6 bujes (5 g c/u)
    # [ESTIMADO] NO estan en la tabla del equipo (su total de 3.287 kg no los incluye):
    "masa_motor_rueda": 0.152,       # CHR-GM37-520 ~152 g [DATASHEET] (el PDR pone 280 g motor+rueda, "generous")
    "masa_rueda": 0.055,             # rueda 80 x 35 mm con cubo, x2
    "masa_caja_motor_rueda": 0.0,    # soporte aparte del motor de rueda, x2 (prototipo 1: es parte de la tibia)
    # OJO: las masas de piezas impresas de arriba (placas, piernas, cajas) son volumen del CAD x
    # 1.00 g/cm3: la densidad que pone SolidWorks cuando la pieza no tiene material. No son
    # pesadas. El PLA solido es 1.24 g/cm3 y una pieza impresa con relleno suele quedar en
    # 0.6-0.9. Con masa_total_medida (el robot pesado en una bascula) se corrigen todas juntas.
    "prototipo": 1,                  # 1 = el robot que tienen (MDR); 2 = CAD/prototype2 (perfil v2)
    "perfil": "real",                # lo pone --perfil (ver PERFILES al final)
    "masa_electronica": 0.240,       # [ESTIMADO] el PDR pone 400 g como cota "generous": PESAR
    #   (PCB + L298N + UNO Q + IMU + arnes (fusible, switch, XT60) + BMS

    # Posiciones dentro del chasis [x, y, z] (m). x = hacia la cara, y = izquierda, z = arriba;
    # origen = eje de los motores de cadera, a la altura de la cara superior de la placa base.
    # Interior del chasis (CAD): x de -0.109 (placa trasera) a +0.109 (placa frontal),
    # y de -0.115 a +0.115 (230 mm entre paneles).
    # Bateria: "al centro, hacia atras" [EQUIPO]. Sus 229 mm caben justo a lo ancho (230 mm), asi que
    # va de izquierda a derecha, acostada sobre la placa base y pegada a la placa trasera.
    # Acostada / parada y la distancia exacta a la placa trasera son SUPOSICION: MEDIR.
    # La bateria va FUERA del robot (cable a la bateria) [EQUIPO, 7 dic]: no suma peso ni mueve el
    # centro de masa. Electricamente es la misma (bateria, BMS y fusible siguen en el modelo).
    # True = dentro del chasis, en bateria_x/y/z.
    "bateria_a_bordo": False,
    "bateria_x": -0.073, "bateria_y": 0.000, "bateria_z": 0.0125,
    "bateria_tamano": [0.072, 0.229, 0.025],    # x, y, z: pack 229 x 72 x 25 mm [DATASHEET NEXUS]
    # Electronica: en el centro del piso del chasis (foto desde arriba) [EQUIPO]; tamano [ESTIMADO]
    "electronica_x": 0.000, "electronica_y": 0.000, "electronica_z": 0.015,
    "electronica_tamano": [0.100, 0.080, 0.030],
    # Peso medido del robot completo (kg). None = usar las masas de arriba. Si se pone un numero,
    # las masas que NO vienen de una hoja de datos (piezas impresas, placas, tornilleria,
    # electronica, ruedas) se escalan juntas hasta que el total coincida; RobStride, bateria y
    # motores de rueda quedan fijos (sus pesos son de datasheet).
    "masa_total_medida": None,

    # ==================================================================
    # RUEDAS Y MOTORES DE RUEDA (prototipo actual)
    # Motorreductor DC con escobillas, 50:1, encoder 11 PPR [FIRMWARE], cuerpo de 37 mm
    # (6 tornillos en circulo de 31 mm en la tibia). Lo maneja un L298N desde el riel de 24 V
    # [FIRMWARE motor.c: PWM en EN, IN fijos]. Valores electricos: hoja de datos CHR-GM37-520 (abajo).
    # ==================================================================
    "radio_rueda": 0.040,                # rueda de 80 mm [EQUIPO PDR: D = 0.080 m]
    "ancho_rueda": 0.035,
    "y_rueda": 0.174,                    # centro del robot -> centro de cada rueda
    # Motor de rueda: CHIHAI CHR-GM37-520 ABHL (= JGB37-520) 50:1, encoder Hall 11 PPR [DATASHEET].
    # Coincide con el firmware (11 PPR x 4 x 50 = 2200) y con el PDR ("105 RPM at rated load").
    # OJO: el PDR dice que es de 24 V y el MDR y motor.h dicen 12 V. Mirar la etiqueta y poner
    # aqui 12 o 24. Los dos estan en RUEDA_DATASHEET (abajo); el resto se calcula solo.
    "rueda_version_V": 24,
    "rueda_vel_sin_carga": None,         # None = la de la hoja de datos (192 rpm a su voltaje)
    "rueda_corriente_bloqueo": None,     # None = hoja de datos (12 V: 3.5 A, 24 V: 2.5 A)
    "rueda_corriente_vacio": None,       # None = hoja de datos (12 V: 0.16 A, 24 V: 0.10 A)
    "rueda_torque_bloqueo": 0.98,        # 10 kgf*cm en la rueda [DATASHEET]
    "rueda_eficiencia_caja": None,       # None = derivada del torque de bloqueo
    "rueda_friccion_caja": None,         # None = derivada: ke x corriente sin carga
    "rueda_escala_vel": 1.0,             # variaciones entre motores (las usa el entrenamiento)
    "rueda_escala_bloqueo": 1.0,
    "rueda_juego_grados": 1.5,           # juego (backlash) de la caja [ESTIMADO]
    "rueda_inercia_reflejada": 0.0015,   # kg*m^2 (rotor x 50^2) [ESTIMADO]
    "riel_ruedas_V": 23.8,               # buck de 24 V medido 23.8 V [EQUIPO, MDR]
    # [DATASHEET ST L298] caida total tipica = VCEsat(H)+VCEsat(L): 2.55 V a 1 A, 3.7 V a 2 A
    "l298n_caida_base": 1.40,
    "l298n_caida_por_A": 1.15,
    "l298n_corriente_max": 0.0,          # 0 = el L298N NO limita corriente (no tiene sensado en la
                                         # placa), igual que el real. Hoja de datos: 2 A DC, 2.5 A
                                         # repetitivo, 3 A pico: evaluar.py avisa si se pasa.
                                         # (Antes estaba en 2.0: recortaba la corriente, el real no.)
    "pwm_frecuencia_Hz": 5000,           # TIM1: 170 MHz / 34000 [FIRMWARE main.c]
    # Como llega el PWM al L298N. Su placa (motor.c): PWM en el pin EN y direccion en IN1/IN2.
    #   "en_coast": en el tiempo apagado el puente se suelta y la corriente se descarga por los
    #               diodos. Con el duty del mismo signo el motor NO frena. Es su placa.
    #   "promedio": modelo anterior (voltaje promedio = duty x riel; frena con cualquier duty).
    "pwm_modo": "en_coast",
    # Inductancia del motor de rueda: decide cuanta corriente entra con cada pulso de PWM.
    # [ESTIMADO: no esta en la hoja; motores 520 de 24 V ~1-5 mH]. Se calibra con el log real
    # de WHEEL_TUNE: el duty que necesita la rueda en el aire para ir a 3 rad/s
    # (prueba_ruedas.py --real): ~320 por mil = poca inductancia, ~600 = 3 mH o mas.
    "rueda_inductancia_H": 0.003,
    "l298n_caida_diodos": 1.6,           # [ESTIMADO] los dos diodos de rueda libre del modulo
    "encoder_cuentas_vuelta": 11 * 4 * 50,   # 2200 [FIRMWARE]

    # ==================================================================
    # CADERAS: RobStride 01 en modo MIT por CAN, alimentados directo de la bateria
    # ==================================================================
    "rs01_kt": 1.22,                     # N*m/A rms en la salida [DATASHEET]
    "rs01_r_fase": 0.29,                 # ohm por fase (0.58 ohm linea a linea) [DATASHEET]
    "rs01_vel_sin_carga_36V": 33.0,      # rad/s (315 rpm a 36 V) [DATASHEET]
    "rs01_torque_pico": 17.0,            # N*m [DATASHEET]
    "rs01_potencia_reposo_W": 1.5,       # driver + encoder, cada motor [ESTIMADO: no publicado]
    "rs01_friccion": 0.61,               # derivado: corriente sin carga 0.5 A rms x Kt 1.22 [DATASHEET]
                                         # (se modela toda como friccion seca: suposicion)
    "rs01_inercia_reflejada": 0.002,     # kg*m^2 [ESTIMADO]
    # ==================================================================
    # RUEDAS CON ROBSTRIDE 05 (version futura, MDR: "Will be replaced by Robstride 05")
    # Activar con  --set rueda_tipo=rs05   (o cambiar aqui). [DATASHEET RobStride 05]
    # ==================================================================
    "rueda_tipo": "motorreductor",       # "motorreductor" (actual: CHR-GM37-520 + L298N) o "rs05"
    "rs05_kt": 0.94,                     # N*m/A rms [DATASHEET]
    "rs05_r_fase": 1.36,                 # 2.72 ohm linea-linea / 2: dato publicado para la EduLite 05;
                                         # el RS05 estandar no lo publica [DATASHEET EduLite]: MEDIR
    "rs05_vel_sin_carga_48V": 50.3,      # 480 rpm +-10 % a 48 V [DATASHEET]
    "rs05_torque_pico": 5.5,             # N*m [DATASHEET]
    "rs05_torque_nominal": 1.6,          # N*m a 100 rpm [DATASHEET]
    "rs05_friccion": 0.13,               # derivado: 0.14 A rms sin carga x 0.94 [DATASHEET]
    "rs05_masa": 0.191,                  # 191 g +-10 g [DATASHEET]
    "rs05_potencia_reposo_W": 1.5,       # [ESTIMADO: no publicado] (mismo valor que el RS01)
    "rs05_inercia_reflejada": 0.0004,    # kg*m^2 [ESTIMADO: no publicado]
    "rs05_cuentas_vuelta": 16384,        # encoder absoluto de 14 bits en la salida [DATASHEET]
    "rs05_vel_max_mit": 33.0,            # rango de velocidad del protocolo MIT del RS05 (rad/s)
                                         # [REPO RobStride_Control/python/robstride_dynamics/table.py]
    "rs05_rueda_kd": 0.5,                # N*m por rad/s: ganancia de velocidad del modo MIT
                                         # [SUPUESTO: su firmware no tiene ruedas RS05; la ajusta entrenar.py]
    "cadera_torque_max": 12.0,           # HIP_TORQUE_LIMIT_NM [FIRMWARE wheel_hip_imu_fused]
    "cadera_kp": 80.0,                   # HIP_KP [FIRMWARE]
    "cadera_kd": 1.0,                    # HIP_KD [FIRMWARE]

    # ==================================================================
    # ENERGIA: bateria NEXUS 10S1P (Samsung 50S), BMS DALY, fusible de 2 A [EQUIPO, MDR]
    # ==================================================================
    "bateria_celdas_serie": 10,
    "bateria_capacidad_Ah": 5.0,         # 180 Wh / 36 V
    "bateria_carga_inicial": 0.90,       # estado de carga al empezar (0-1)
    "bateria_resistencia_ohm": 0.14,     # 10 x 14 mOhm (impedancia AC max de la 50S) [DATASHEET];
                                         # BMS, cables y fusible suman mas: MEDIR
    "bateria_corte_V": 27.0,             # "recommended cut off 27 V", minimo 25 V [DATASHEET NEXUS]
    "fusible_A": 2.0,                    # 0 = sin fusible
    "fusible_factor_fusion": 1.4,        # se quema por encima de 1.4 x 2 A = 2.8 A...
    "fusible_tau_s": 3.0,                # ...tras unos segundos (2x -> ~2 s, 4x -> ~0.4 s)
    "buck24_eficiencia": 0.90,           # TPS54560
    "buck24_corriente_max": 5.0,
    "electronica_W": 9.0,                # computadora + sensores + PCB: 9 W [EQUIPO PDR, estimado del
                                         # equipo]. MEDIR: corriente de bateria con motores apagados
    "buck5_eficiencia": 0.85,

    # ==================================================================
    # SENSORES Y TIEMPOS (lo que ve el controlador, no la verdad)
    # ==================================================================
    "sensores_realistas": True,          # False = el controlador ve el estado perfecto
    "imu_xyz": [0.0, 0.0, 0.03],         # posicion del BNO085 [ESTIMADO]
    "imu_periodo_s": 0.005,              # Game Rotation Vector a 200 Hz: BNO085_Init(5000) [FIRMWARE]
    "imu_latencia_s": 0.0037,            # 3.7 ms a 200 Hz [DATASHEET BNO08X fig. 6-15]
    # [DATASHEET fig. 6-14] error estatico 1.5 deg, dinamico 2.5 deg, gyro 3.1 deg/s:
    # son cotas maximas, no ruido. El ruido de abajo no esta publicado: MEDIR (30 s quieto).
    # El angulo del Game Rotation Vector es la integral del giroscopio (corregida lento con el
    # acelerometro): es suave. Antes habia 0.10 deg de ruido BLANCO en cada muestra: con
    # BAL_KP 120 x WHEEL_KP 680 eso solo hacia vibrar las ruedas en la simulacion (~140 por mil
    # de ruido en el duty). 0.01 deg ~ resolucion del cuaternion Q14. VERIFICAR con el log
    # real: desviacion estandar de "ang=" con el robot quieto en la mano.
    "imu_ruido_grados": 0.01,            # ruido del angulo (blanco, por muestra)
    "imu_ruido_gyro_dps": 0.30,          # ruido del giroscopio (grados/s)
    "imu_sesgo_gyro_dps": 0.0,           # sesgo del giroscopio
    "imu_desalineacion_grados": 0.0,     # IMU montada torcida (pitch)
    "imu_fuga_aceleracion": 0.03,        # fraccion de la aceleracion que contamina el angulo
    "imu_fuga_tau_s": 1.0,               # [ESTIMADO] que tan lento corrige el acelerometro (filtro de la fuga)
    "imu_deriva_yaw_dps": 0.0083,        # 0.5 grados/min [DATASHEET fig. 6-14]
    "can_latencia_s": 0.005,             # la respuesta del RobStride se lee en el ciclo siguiente
    "can_perdida": 0.0,                  # probabilidad de perder un mensaje (retransmision apagada)
    "retardo_actuacion_s": 0.001,
    "periodo_control": 0.005,            # 200 Hz [FIRMWARE]

    # ==================================================================
    # ENTORNO
    # ==================================================================
    "superficie": "madera",              # madera (cancha), baldosa, concreto, alfombra, mojado, goma
    "aire_densidad": 1.204,              # kg/m^3 (0 = sin aire)
    "aire_viscosidad": 1.8e-5,
    "viento_medio": [0.0, 0.0],          # m/s [x, y] en el mundo
    "viento_rafagas": 0.0,               # desviacion estandar de las rafagas (m/s)
    "viento_tau_s": 2.0,                 # duracion tipica de una rafaga
    "pendiente_grados": 0.0,             # inclina la gravedad (simula una pendiente)

    # ==================================================================
    # GEOMETRIA DE LA PIERNA (de los STL del CAD)
    # ==================================================================
    "cadera_motor_xz": [0.000, 0.045],   # eje del RobStride (centro del arco del panel lateral)
    "cadera_libre_xz": [0.090, 0.075],   # agujero con rodamiento del panel lateral
    "largo_femur_motor": 0.2349,
    "largo_femur_libre": 0.1965,
    "tibia_A_B": 0.045,
    "tibia_A_rueda": 0.234,
    "y_femur_libre": 0.134,
    "y_femur_motor": 0.142,
    "y_tibia": 0.150,
    "y_motor_cadera": 0.119,

    # ==================================================================
    # POSTURA, MANEJO Y CONTROLADORES
    # ==================================================================
    "altura_inicial": 0.265,             # altura de la placa base sobre el piso (0.11 - 0.38)
    "vel_max": 0.44,                     # m/s [EQUIPO, especificacion]
    "giro_max": 1.5,
    "aceleracion_max": 0.8,
    "paso_velocidad_tecla": 0.10,
    "paso_giro_tecla": 0.40,
    "paso_ladeo_tecla": 0.10,
    "ladeo_max": 0.35,
    "inclinacion_curvas": 0.0,

    # Controlador del equipo = copia de balance.h [FIRMWARE]
    "team_bal_kp": 150.0, "team_bal_ki": 400.0, "team_bal_kd": 8.0, "team_bal_v_max": 20.0,
    "team_wheel_kp": 80.0, "team_wheel_ki": 100.0, "team_duty_max": 900.0,
    "team_speed_alpha": 0.5, "team_caida_rad": 0.65, "team_rampa_s": 0.15, "team_vel_k": 0.1, "team_pos_k": 0.08,

    # Controlador del robot simulado:
    #   "firmware_c" = compila y corre SU balance.c real (firmware_sil.py), sin traduccion.
    #   "python"     = la traduccion a Python de controllers.py (con team_* de arriba).
    "controlador": "firmware_c",
    # #define de balance.h que se quieren cambiar SIN tocar sus archivos (vacio = balance.h tal cual).
    # Tambien desde la linea de comandos: --set BAL_KI=400 --set WHEEL_KP=80
    "firmware_defines": {},
    # Carpeta Core/ del firmware que se compila. None = ../firmware/wheel_hip_imu_fused/Core (el del repo,
    # tal cual). "firmware_propuesta" = copia con los cambios propuestos (ganancias + velocidad/posicion).
    "firmware_dir": None,
    # Como se armo el robot (main.c guarda como "derecho" la pose en que lo sostienen quieto):
    #   "nivel"      = lo sostienen con el chasis nivelado, como hace el equipo (desde el MDR).
    #                  El CoM no queda sobre el eje: el setpoint (s=) dice cuanto inclinarse.
    #   "equilibrio" = lo sostienen justo en su punto de equilibrio (ideal: error de setpoint 0).
    #                  Era lo que hacia la simulacion antes: por eso nunca se iba rodando.
    "armado": "nivel",
    # Cuanto NO estaba nivelado cuando lo armaron (grados, + = hacia la cara). Con el firmware
    # del MDR (sin velocidad/posicion) cualquier error de 0.1 deg ya lo hace irse rodando.
    "error_armado_deg": 0.0,
    # Setpoint ("s=" por USB), en grados desde el nivel armado.
    #   None = el valor inicial de main.c (MDR: setpoint_rad = -0.08 rad = -4.58 deg), con signo_real.
    #   Un numero = ese valor en grados, en el marco de la simulacion (+ = hacia la cara).
    "setpoint_deg": None,
    # Signo del firmware real respecto de la simulacion. En la simulacion + es hacia la cara y el
    # equilibrio queda ~5 deg hacia la cara. SUPUESTO: en el robot real s = -4.58 deg tambien es
    # hacia la cara (el firmware real tiene el signo al reves) -> -1. Si el robot real se inclina
    # hacia ATRAS cuando balancea, poner +1. VERIFICAR mirando el robot.
    "signo_real": -1.0,
    # main.c (7 dic): "p= i= d=" por USB. balance.h arranca con BAL_KP=KI=KD=0 y el equipo las
    # manda en vivo. None = usar las de balance.h. Ej: [150, 400, 8]
    "pid_usb": None,


    # Simulacion
    "paso_tiempo": 0.001,
}

# Hoja de datos CHIHAI CHR-GM37-520 ABHL, relacion 50:1 (por voltaje)
RUEDA_DATASHEET = {
    12: dict(V=12.0, rpm_vacio=192.0, I_vacio=0.16, I_bloqueo=3.5),
    24: dict(V=24.0, rpm_vacio=192.0, I_vacio=0.10, I_bloqueo=2.5),
}


def rueda(cfg):
    """Constantes del motor de rueda calculadas desde la hoja de datos (o lo que se haya medido)."""
    import math
    d = RUEDA_DATASHEET[int(cfg["rueda_version_V"])]
    V0 = d["V"]
    w0 = cfg["rueda_vel_sin_carga"] or d["rpm_vacio"] * 2 * math.pi / 60
    w0 *= cfg.get("rueda_escala_vel", 1.0)
    Is = (cfg["rueda_corriente_bloqueo"] or d["I_bloqueo"]) * cfg.get("rueda_escala_bloqueo", 1.0)
    Inl = cfg["rueda_corriente_vacio"] or d["I_vacio"]
    R = V0 / Is
    ke = (V0 - Inl * R) / w0                  # V/(rad/s) en la rueda = N*m/A
    fric = cfg["rueda_friccion_caja"]
    if fric is None:
        fric = ke * Inl
    eta = cfg["rueda_eficiencia_caja"]
    if eta is None:
        eta = (cfg["rueda_torque_bloqueo"] + fric) / (ke * Is)
    return dict(V0=V0, w0=w0, Is=Is, Inl=Inl, R=R, ke=ke, eta=min(eta, 1.0), fric=fric)


MASAS_DATASHEET = ("masa_motor_cadera", "masa_bateria")      # + motor de rueda (segun el tipo)
MASAS_ESCALABLES = ("masa_femur_motor", "masa_femur_libre", "masa_tibia", "masa_caja_motor",
                    "masa_panel_lateral", "masa_placa_frontal", "masa_placa_trasera",
                    "masa_placa_base", "masa_tornilleria", "masa_electronica", "masa_rueda")


def aplicar_peso_medido(cfg):
    """Si masa_total_medida tiene un numero, escala las masas que no son de datasheet para que el
    total coincida. Devuelve una copia (no cambia cfg)."""
    c = dict(cfg)
    medida = c.get("masa_total_medida")
    if not medida:
        return c
    total = total_mass(c)
    fija = total - _masa_escalable(c)
    k = (float(medida) - fija) / _masa_escalable(c)
    if k <= 0.2:
        raise SystemExit(f"masa_total_medida = {medida} kg es menor que lo que ya pesan las partes de "
                         f"datasheet ({fija:.3f} kg): revisa el numero.")
    for key in MASAS_ESCALABLES:
        c[key] = c[key] * k
    c["masa_total_medida"] = None
    c["_factor_masas"] = k
    return c


def _masa_escalable(c):
    return (2 * (c["masa_femur_motor"] + c["masa_femur_libre"] + c["masa_tibia"] + c["masa_caja_motor"]
                 + c["masa_panel_lateral"] + c["masa_rueda"])
            + c["masa_placa_frontal"] + c["masa_placa_trasera"] + c["masa_placa_base"]
            + c["masa_tornilleria"] + c["masa_electronica"])


def masa_bateria_robot(cfg):
    """Masa de bateria que carga el robot (0 si la bateria va afuera)."""
    return cfg["masa_bateria"] if cfg.get("bateria_a_bordo", True) else 0.0


def es_rs05(cfg):
    return str(cfg.get("rueda_tipo", "motorreductor")).lower() == "rs05"


def cpr_rueda(cfg):
    return cfg["rs05_cuentas_vuelta"] if es_rs05(cfg) else cfg["encoder_cuentas_vuelta"]


def masa_motor_rueda(cfg):
    """Motor de rueda + su soporte (si es una pieza aparte)."""
    m = cfg["rs05_masa"] if es_rs05(cfg) else cfg["masa_motor_rueda"]
    return m + cfg.get("masa_caja_motor_rueda", 0.0)


# Masas que NO vienen de la tabla del equipo (para avisar en pantalla)
MASAS_ESTIMADAS = ("masa_motor_rueda", "masa_rueda", "masa_electronica")


def apply_overrides(cfg, items):
    """items: lista de 'nombre=valor' desde la linea de comandos."""
    import ast
    for it in items or []:
        k, v = it.split("=", 1)
        k = k.strip()
        if k.isupper():                       # un #define de balance.h, ej: --set BAL_KI=400
            fd = dict(cfg.get("firmware_defines") or {})
            fd[k] = ast.literal_eval(v)
            cfg["firmware_defines"] = fd
            continue
        if k not in cfg:
            raise SystemExit(f"Parametro desconocido: {k}. Revisa config.py")
        try:
            cfg[k] = ast.literal_eval(v)
        except Exception:
            cfg[k] = v
    return cfg


def total_mass(cfg):
    c = cfg
    return (2 * (c["masa_femur_motor"] + c["masa_femur_libre"] + c["masa_tibia"] + c["masa_caja_motor"]
                 + c["masa_motor_cadera"] + c["masa_panel_lateral"] + masa_motor_rueda(c) + c["masa_rueda"])
            + masa_bateria_robot(c) + c["masa_placa_frontal"] + c["masa_placa_trasera"] + c["masa_placa_base"]
            + c["masa_tornilleria"] + c["masa_electronica"])


# ---------------------------------------------------------------- perfiles
# Tres simulaciones separadas (--perfil en sim.py, evaluar.py, prueba_ruedas.py y entrenar.py):
#   real      = el robot que tienen hoy, tal cual: prototipo 1, firmware del repo
#               (firmware/wheel_hip_imu_fused, valores del MDR), armado nivelado + s= de main.c.
#               Aqui no va nada inventado: solo cambia con datos medidos del robot real.
#   propuesta = el mismo robot con firmware_propuesta/ (sus ganancias del MDR + velocidad y
#               posicion). NO esta en el robot real: es lo que proponemos probar.
#   v2        = CAD/prototype2: chasis 1.5 (paredes y placa base a la mitad del espesor),
#               piernas con placas de aluminio, ruedas con RobStride 05 y firmware_v2_propuesta/.
#               Las masas son estimadas (los .SLDPRT no se pueden leer aqui): ver abajo.
PERFILES = {
    "real": dict(),
    "propuesta": dict(firmware_dir="firmware_propuesta"),
    "v2": dict(
        prototipo=2,
        firmware_dir="firmware_v2_propuesta",
        # El prototipo 2 no existe: se supone que s= se ajusta a su punto de equilibrio (como hicieron
        # con el prototipo 1). Los escenarios armado_cara / armado_atras prueban 1 grado de error.
        armado="equilibrio",
        # el lazo de velocidad del RS05 (kd 0.5 N*m por rad/s) es mas rapido que 1 ms con la inercia
        # de la rueda: con paso de 1 ms la simulacion se vuelve inestable (no el robot). 0.25 ms = 4 kHz.
        paso_tiempo=0.00025,
        rueda_tipo="rs05",
        # [ESTIMADO] chasis 1.5: mitad del espesor de paredes y placa base (CAD/README.md) -> mitad
        # de la masa del prototipo 1 (no se descuentan las ranuras nuevas)
        masa_placa_base=0.232, masa_panel_lateral=0.091, masa_placa_frontal=0.088, masa_placa_trasera=0.080,
        # [ESTIMADO] piernas: placa de aluminio 6061 de 1/8" con el contorno de cada pieza
        # (area del STL del prototipo 1) + relleno impreso de la mitad del espesor
        masa_femur_motor=0.120, masa_femur_libre=0.116, masa_tibia=0.130,
        # [ESTIMADO] cajas impresas del RS05 (RS05_case_inside + RS05_case_outside_v2), por rueda
        masa_caja_motor_rueda=0.060,
        # [ESTIMADO] rodamientos de agujas, rodamientos y tornillos de hombro nuevos
        masa_tornilleria=0.200,
    ),
}
PERFILES_DESC = {
    "real": "prototipo 1 + firmware del repo (MDR), tal cual",
    "propuesta": "prototipo 1 + firmware_propuesta (MDR + velocidad/posicion)",
    "v2": "prototipo 2 (CAD/prototype2) + ruedas RS05 + firmware_v2_propuesta",
}


def aplicar_perfil(cfg, nombre):
    """Copia de cfg con los valores del perfil (real, propuesta o v2)."""
    if nombre not in PERFILES:
        raise SystemExit(f"Perfil desconocido: {nombre}. Opciones: {', '.join(PERFILES)}")
    c = dict(cfg)
    c.update(PERFILES[nombre])
    c["perfil"] = nombre
    return c
