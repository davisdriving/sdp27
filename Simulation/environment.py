"""
environment.py - El entorno del robot: superficies, aire/viento, pendientes,
obstaculos, y los escenarios adversos (nombrados y aleatorios) que usan
sim.py, evaluar.py y entrenar.py.
"""
import numpy as np

# Rueda de goma sobre cada piso: mu = friccion, crr = coeficiente de resistencia a la rodadura.
# Valores tipicos de literatura para goma blanda; MEDIR mu con la prueba de la tabla inclinada.
SUPERFICIES = {
    "madera":   dict(mu=0.75, crr=0.006, rgba="0.80 0.62 0.40 1", desc="madera barnizada (cancha de basquet)"),
    "baldosa":  dict(mu=0.60, crr=0.005, rgba="0.85 0.85 0.82 1", desc="baldosa / linoleo"),
    "concreto": dict(mu=0.85, crr=0.008, rgba="0.62 0.62 0.62 1", desc="concreto pulido"),
    "alfombra": dict(mu=0.90, crr=0.025, rgba="0.45 0.20 0.22 1", desc="alfombra de oficina"),
    "mojado":   dict(mu=0.25, crr=0.006, rgba="0.55 0.75 0.95 0.6", desc="piso mojado / encerado"),
    "goma":     dict(mu=1.00, crr=0.012, rgba="0.20 0.22 0.25 1", desc="piso de goma de gimnasio"),
}

# Zona de superficies (a 3 m a la derecha del inicio, en y = -3). Se maneja hasta ahi.
ZONAS = [
    # nombre, superficie, tipo, pos, size, quat
    ("zona_alfombra", "alfombra", "box", (1.25, -3.0, 0.002), (0.75, 0.60, 0.002), None),
    ("zona_mojado", "mojado", "box", (3.25, -3.0, 0.0005), (0.75, 0.60, 0.0005), None),
    ("cable", "goma", "cylinder", (4.60, -3.0, 0.004), (0.004, 0.60), (0.7071068, 0.7071068, 0, 0)),
    ("umbral_puerta", "madera", "box", (5.40, -3.0, 0.006), (0.04, 0.60, 0.006), None),
]
N_OBSTACULOS = 6          # obstaculos que el aleatorizador mueve al camino del robot
OBST_MEDIO_ALTO = 0.03     # caja de 6 cm de alto enterrada: la altura visible se elige con z


# ======================================================================
class Wind:
    """Viento medio + rafagas (proceso de Ornstein-Uhlenbeck), en el mundo."""

    def __init__(self, mean_xy, sigma, tau, rng):
        self.mean = np.array([mean_xy[0], mean_xy[1], 0.0], float)
        self.sigma, self.tau, self.rng = float(sigma), max(float(tau), 0.1), rng
        self.gust = np.zeros(3)

    def step(self, dt):
        if self.sigma > 0:
            a = dt / self.tau
            self.gust[:2] += -a * self.gust[:2] + self.sigma * np.sqrt(2 * a) * self.rng.standard_normal(2)
        return self.mean + self.gust


class Environment:
    """Aplica el entorno a un modelo MuJoCo ya cargado (sin recompilar)."""

    def __init__(self, robot):
        import mujoco
        self.mj = mujoco
        self.r = robot
        m = robot.m
        gid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
        self.g_floor = gid("piso")
        self.g_zonas = {gid(z[0]): z[1] for z in ZONAS if gid(z[0]) >= 0}
        self.g_obst = [gid(f"obst_{i}") for i in range(N_OBSTACULOS)]
        self.g_obst = [g for g in self.g_obst if g >= 0]
        self.obst_pos0 = {g: m.geom_pos[g].copy() for g in self.g_obst}
        self.gravity0 = m.opt.gravity.copy()
        self.wind = Wind((0, 0), 0, 1, np.random.default_rng(0))
        self.surface = "madera"
        self.crr_by_geom = {}
        self._f6 = np.zeros(6)

    def reset(self, cfg, scen, rng):
        m = self.r.m
        self.surface = scen.get("superficie", cfg["superficie"])
        s = SUPERFICIES[self.surface]
        m.geom_friction[self.g_floor, 0] = s["mu"]
        self.crr_by_geom = {self.g_floor: s["crr"]}
        for g, name in self.g_zonas.items():
            self.crr_by_geom[g] = SUPERFICIES[name]["crr"]
        # aire y viento
        m.opt.density = float(scen.get("aire_densidad", cfg["aire_densidad"]))
        m.opt.viscosity = float(cfg["aire_viscosidad"])
        self.wind = Wind(scen.get("viento_medio", cfg["viento_medio"]),
                         scen.get("viento_rafagas", cfg["viento_rafagas"]), cfg["viento_tau_s"], rng)
        m.opt.wind[:] = self.wind.step(0.0)
        # pendiente: inclinamos la gravedad (cuesta arriba hacia +x del mundo si direccion = 0)
        ang = np.radians(scen.get("pendiente_grados", cfg["pendiente_grados"]))
        dirn = np.radians(scen.get("pendiente_dir_grados", 0.0))
        g = np.linalg.norm(self.gravity0)
        m.opt.gravity[:] = [-g * np.sin(ang) * np.cos(dirn), -g * np.sin(ang) * np.sin(dirn), -g * np.cos(ang)]
        # obstaculos
        for gi in self.g_obst:
            m.geom_pos[gi] = self.obst_pos0[gi]
        for gi, (x, y, h) in zip(self.g_obst, scen.get("obstaculos", [])):
            m.geom_pos[gi] = [x, y, h - OBST_MEDIO_ALTO]
            self.crr_by_geom[gi] = s["crr"]

    def step(self, dt):
        self.r.m.opt.wind[:] = self.wind.step(dt)

    def rolling_resistance(self, wheel_geoms, wheel_speeds, radius):
        """Torque de resistencia a la rodadura en cada rueda (N*m, se opone al giro)."""
        d, m = self.r.d, self.r.m
        out = np.zeros(len(wheel_geoms))
        for k in range(d.ncon):
            c = d.contact[k]
            for i, gw in enumerate(wheel_geoms):
                other = c.geom2 if c.geom1 == gw else (c.geom1 if c.geom2 == gw else -1)
                if other < 0:
                    continue
                crr = self.crr_by_geom.get(other, SUPERFICIES[self.surface]["crr"])
                self.mj.mj_contactForce(m, d, k, self._f6)
                out[i] += crr * abs(self._f6[0]) * radius
        return -out * np.tanh(np.asarray(wheel_speeds) / 0.5)

    def surface_under(self, wheel_geoms):
        d = self.r.d
        for k in range(d.ncon):
            c = d.contact[k]
            for gw in wheel_geoms:
                other = c.geom2 if c.geom1 == gw else (c.geom1 if c.geom2 == gw else -1)
                if other in self.g_zonas:
                    return self.g_zonas[other]
        return self.surface


# ======================================================================
# Escenarios nombrados (evaluar.py, sim.py --escenario)
# Un escenario es un dict; las claves que falten usan config.py.
#   cfg:        cambios a parametros del hardware/sensores (lo que el robot REAL tiene)
#   masa_escala, bateria_offset, obstaculos, empujones, superficie, viento_*,
#   pendiente_grados, comandos [(t, v, giro, altura)]
# ======================================================================
def _drive_profile(v=0.3):
    return [(0.0, 0.0, 0.0, None), (1.5, v, 0.0, None), (5.0, 0.0, 0.0, None),
            (6.5, -v, 0.0, None), (9.0, 0.0, 0.0, None)]


ESCENARIOS = {
    "nominal":        dict(desc="sin perturbaciones, manejando adelante y atras"),
    "viento":         dict(desc="viento lateral 4 m/s con rafagas de 2 m/s", viento_medio=[0.0, 4.0], viento_rafagas=2.0),
    "rafaga_frontal": dict(desc="rafagas de frente de hasta ~8 m/s", viento_medio=[-3.0, 0.0], viento_rafagas=3.0),
    "alfombra":       dict(desc="alfombra (mas resistencia a la rodadura)", superficie="alfombra"),
    "piso_mojado":    dict(desc="piso mojado (mu = 0.25)", superficie="mojado"),
    "pendiente_5":    dict(desc="pendiente de 5 grados", pendiente_grados=5.0),
    "cables":         dict(desc="cables de 8 mm en el camino", obstaculos=[(0.6, 0.0, 0.008), (1.3, 0.0, 0.008), (-0.6, 0.0, 0.008)]),
    "umbral_puerta":  dict(desc="umbral de puerta de 12 mm", obstaculos=[(0.9, 0.0, 0.012)]),
    "bateria_baja":   dict(desc="bateria al 10 %", cfg=dict(bateria_carga_inicial=0.10)),
    "imu_desalineada": dict(desc="IMU montada 2 grados torcida (con armado nivel = 2 grados de error de setpoint)",
                            cfg=dict(imu_desalineacion_grados=2.0)),
    "armado_cara":    dict(desc="armado 'nivelado' a ojo con 1 grado de error hacia la cara",
                           cfg=dict(imu_desalineacion_grados=1.0)),
    "armado_atras":   dict(desc="armado 'nivelado' a ojo con 1 grado de error hacia atras",
                           cfg=dict(imu_desalineacion_grados=-1.0)),
    "latencia":       dict(desc="IMU con 15 ms de retardo y CAN con 10 ms", cfg=dict(imu_latencia_s=0.015, can_latencia_s=0.010)),
    "can_perdidas":   dict(desc="2 % de mensajes CAN perdidos", cfg=dict(can_perdida=0.02)),
    "masa_mas_20":    dict(desc="todo 20 % mas pesado que el modelo del controlador", masa_escala=1.2),
    "bateria_atras":  dict(desc="bateria 3 cm hacia atras", bateria_offset=[-0.03, 0.0]),
    "juego_caja":     dict(desc="caja de la rueda con 3 grados de juego y el doble de friccion",
                           cfg=dict(rueda_juego_grados=3.0, rueda_friccion_caja=0.18)),
    "empujones":      dict(desc="empujones de 10 N", empujones=[(2.5, 10.0, 0.0, 0.15), (7.5, -10.0, 0.0, 0.15)]),
}
for _k, _v in ESCENARIOS.items():
    _v.setdefault("comandos", _drive_profile())


def random_scenario(rng, intensity=1.0, duration=10.0, drive=True):
    """Escenario aleatorio para entrenar (domain randomization). intensity 0..1."""
    u = lambda a, b: float(rng.uniform(a, b))
    k = intensity
    sc = dict(desc="aleatorio")
    sc["superficie"] = str(rng.choice(list(SUPERFICIES.keys()), p=[0.3, 0.2, 0.15, 0.15, 0.05, 0.15]))
    sc["masa_escala"] = 1.0 + k * u(-0.15, 0.15)
    sc["masa_escala_partes"] = True
    sc["bateria_offset"] = [k * u(-0.025, 0.025), k * u(-0.01, 0.01)]
    sc["viento_medio"] = list(k * rng.normal(0, 1.5, 2))
    sc["viento_rafagas"] = k * u(0, 2.0)
    sc["pendiente_grados"] = k * u(-3.0, 3.0)
    sc["pendiente_dir_grados"] = u(0, 360)
    nob = int(rng.integers(0, 3)) if k > 0 else 0
    sc["obstaculos"] = [(u(-1.5, 2.0), u(-0.3, 0.3), k * u(0.003, 0.010)) for _ in range(nob)]
    sc["empujones"] = [(u(1.0, duration - 1.0), k * rng.normal(0, 6.0), k * rng.normal(0, 3.0), 0.15)
                       for _ in range(int(rng.integers(0, 3)))]
    sc["cfg"] = dict(
        bateria_carga_inicial=u(0.15, 1.0),
        imu_desalineacion_grados=k * u(-1.5, 1.5),
        imu_sesgo_gyro_dps=k * u(-0.5, 0.5),
        imu_latencia_s=u(0.003, 0.003 + k * 0.010),
        can_latencia_s=u(0.004, 0.004 + k * 0.006),
        can_perdida=k * u(0.0, 0.01),
        rueda_juego_grados=u(0.5, 0.5 + k * 2.5),
        rueda_escala_vel=1 + k * u(-0.10, 0.10),       # los "<=" de la hoja de datos dan margen
        rueda_escala_bloqueo=1 + k * u(-0.20, 0.0),
        rs01_kt=1.22 * (1 + k * u(-0.08, 0.08)),
        rs05_kt=0.94 * (1 + k * u(-0.08, 0.08)),
    )
    if drive:
        cmds, t = [(0.0, 0.0, 0.0, None)], 1.0
        while t < duration - 1.0:
            v = u(-0.35, 0.35) if rng.random() < 0.7 else 0.0
            w = u(-0.8, 0.8) if rng.random() < 0.3 else 0.0
            cmds.append((t, v, w, None))
            t += u(1.0, 3.0)
        cmds.append((duration - 1.0, 0.0, 0.0, None))
        sc["comandos"] = cmds
    else:
        sc["comandos"] = [(0.0, 0.0, 0.0, None)]
    return sc
