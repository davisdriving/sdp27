"""
hardware.py - Modelos del hardware real del prototipo (MDR, dic 2026):

  Battery      NEXUS 10S1P (Samsung 50S 21700), 36 V nominal, 27-42 V, BMS con corte
  Fuse         fusible de 2 A del arnes (modelo termico: se calienta con I^2)
  PowerSystem  bateria + fusible + buck 24 V (ruedas) + buck 5 V (electronica)
  RobStride01  actuador de cadera en modo MIT, a voltaje de bateria, con perdidas
  WheelDrive   motorreductor CHR-GM37-520 50:1 (12 o 24 V) + L298N en el riel de 24 V, con juego
  WheelRS05    rueda con RobStride 05 (opcion futura)

No depende de MuJoCo (se puede probar por separado).
"""
import numpy as np

# Curva de voltaje en circuito abierto de una celda 21700 tipo Samsung 50S (aprox.)
_SOC = np.array([0.0, 0.03, 0.07, 0.12, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00])
_OCV = np.array([2.70, 3.10, 3.28, 3.40, 3.48, 3.56, 3.62, 3.68, 3.76, 3.85, 3.95, 4.06, 4.18])


class Battery:
    def __init__(self, cfg):
        self.ns = int(cfg["bateria_celdas_serie"])
        self.cap_As = cfg["bateria_capacidad_Ah"] * 3600.0
        self.R = cfg["bateria_resistencia_ohm"]
        self.v_cut = cfg["bateria_corte_V"]
        self.reset(cfg["bateria_carga_inicial"])

    def reset(self, soc):
        self.soc = float(np.clip(soc, 0.0, 1.0))
        self.v = self.ocv()
        self.i = 0.0
        self.cut = False
        self.low_t = 0.0
        self.energy_J = 0.0

    def ocv(self):
        return self.ns * float(np.interp(self.soc, _SOC, _OCV))

    def solve(self, p_load):
        """Voltaje y corriente para una carga de potencia constante p_load (W)."""
        e = self.ocv()
        if p_load <= 0.0:                       # regenerando (poco comun): cargamos la bateria
            i = p_load / max(e, 1.0)
            return e - i * self.R, i
        disc = e * e - 4.0 * self.R * p_load
        if disc < 0.0:                          # pide mas potencia de la que puede dar: colapsa
            return 0.5 * e, 0.5 * e / self.R
        v = 0.5 * (e + np.sqrt(disc))
        return v, p_load / v

    def step(self, p_load, dt):
        if self.cut:
            self.v, self.i = 0.0, 0.0
            return
        self.v, self.i = self.solve(p_load)
        self.soc = max(0.0, self.soc - self.i * dt / self.cap_As)
        self.energy_J += self.v * self.i * dt
        # el BMS corta si el voltaje queda bajo el limite por mas de 0.3 s
        self.low_t = self.low_t + dt if self.v < self.v_cut else 0.0
        if self.low_t > 0.3:
            self.cut = True


class Fuse:
    """Fusible con modelo termico de primer orden.
    theta = calentamiento normalizado; se funde cuando theta >= 1.
    Corriente constante I: tiempo de fusion = -tau * ln(1 - (I_min/I)^2), con I_min = factor * nominal.
    Con 2 A, factor 1.4, tau 3 s: 4 A -> ~2 s, 6 A -> ~0.7 s, 10 A -> ~0.24 s (similar a un fusible de cuchilla)."""

    def __init__(self, cfg):
        self.rating = float(cfg["fusible_A"] or 0.0)
        self.enabled = self.rating > 0
        self.i_min = cfg["fusible_factor_fusion"] * self.rating if self.enabled else 1.0
        self.tau = cfg["fusible_tau_s"]
        self.reset()

    def reset(self):
        self.theta = 0.0
        self.theta_max = 0.0
        self.blown = False
        self.t_blow = None

    def step(self, i, dt, t):
        if not self.enabled or self.blown:
            return
        self.theta += ((i / self.i_min) ** 2 - self.theta) * dt / self.tau
        self.theta_max = max(self.theta_max, self.theta)
        if self.theta >= 1.0:
            self.blown = True
            self.t_blow = t


class PowerSystem:
    """Bateria -> fusible -> {RobStride 01 (directo), buck 24 V -> L298N -> ruedas, buck 5 V -> electronica}."""

    def __init__(self, cfg):
        self.batt = Battery(cfg)
        self.fuse = Fuse(cfg)
        self.eff24 = cfg["buck24_eficiencia"]
        self.v24 = cfg["riel_ruedas_V"]
        self.i24_max = cfg["buck24_corriente_max"]
        self.p_elec = cfg["electronica_W"] / cfg["buck5_eficiencia"]
        self.p_hips = 0.0
        self.p_wheels = 0.0

    def reset(self, soc):
        self.batt.reset(soc)
        self.fuse.reset()

    @property
    def on(self):
        return not (self.fuse.blown or self.batt.cut)

    @property
    def v_bus(self):
        return self.batt.v if self.on else 0.0

    def rail24(self):
        """Voltaje del riel de las ruedas (el buck necesita ~1 V de margen)."""
        if not self.on:
            return 0.0
        return min(self.v24, self.batt.v - 1.0)

    def step(self, p_hips, i_rail24, dt, t):
        """p_hips: potencia electrica de las dos caderas (W); i_rail24: corriente que sacan las ruedas del riel."""
        if not self.on:
            self.batt.step(0.0, dt)
            return
        i24 = min(max(i_rail24, 0.0), self.i24_max)
        self.p_hips, self.p_wheels = p_hips, self.rail24() * i24 / self.eff24
        self.batt.step(p_hips + self.p_wheels + self.p_elec, dt)
        self.fuse.step(self.batt.i, dt, t)


class RobStride01:
    """Cadera: control MIT dentro del driver (tau = kp*(q*-q) + kd*(qd*-qd) + t_ff), limite de torque
    configurable, curva torque-velocidad segun el voltaje de bateria, y potencia electrica."""

    def __init__(self, cfg, modelo="rs01"):
        if modelo == "rs05":
            self.kt = cfg["rs05_kt"]
            self.r_ph = cfg["rs05_r_fase"]
            self.w36 = cfg["rs05_vel_sin_carga_48V"] * 36.0 / 48.0
            self.peak = cfg["rs05_torque_pico"]
            self.p_idle = cfg["rs05_potencia_reposo_W"]
        else:
            self.kt = cfg["rs01_kt"]
            self.r_ph = cfg["rs01_r_fase"]
            self.w36 = cfg["rs01_vel_sin_carga_36V"]
            self.peak = cfg["rs01_torque_pico"]
            self.p_idle = cfg["rs01_potencia_reposo_W"]

    def torque(self, q, qd, q_des, kp, kd, t_ff, limit, v_bus):
        if v_bus <= 1.0:
            return 0.0                      # sin energia: la cadera queda suelta
        lim = min(limit, self.peak)
        tau = float(np.clip(kp * (q_des - q) - kd * qd + t_ff, -lim, lim))
        if tau * qd > 0.0:                  # motorizando: el voltaje limita la velocidad
            w_nl = self.w36 * v_bus / 36.0
            lim_w = lim * max(0.0, 1.0 - abs(qd) / w_nl)
            tau = float(np.clip(tau, -lim_w, lim_w))
        return tau

    def power(self, tau, qd, powered=True):
        if not powered:
            return 0.0
        i = abs(tau) / self.kt
        return tau * qd + 3.0 * i * i * self.r_ph + self.p_idle

    def current_rms(self, tau):
        return abs(tau) / self.kt


class WheelDrive:
    """Motorreductor CHR-GM37-520 50:1 (12 o 24 V) manejado por un L298N desde el riel de 24 V.

    Entrada: voltaje promedio pedido (V = duty x riel, con signo).
    - El L298N pierde drop0 + drop1*|I| voltios.
    - pwm_modo "en_coast" (como su placa: motor.c pone el PWM en el pin EN y la direccion en
      IN1/IN2): en el tiempo apagado del PWM el puente se suelta y la corriente se descarga
      por los diodos (decaimiento rapido). Consecuencia: con el duty del mismo signo el motor
      NO frena; solo frena cuando el duty cambia de signo. Se calcula la corriente promedio
      de cada periodo de PWM (5 kHz) con la inductancia del motor, en modo continuo o
      discontinuo.
    - pwm_modo "promedio" (modelo anterior): I = (duty*V - ke*w_motor) / R, frena con
      cualquier duty.
    - torque = eta * ke * I.
    - Juego de la caja (backlash): cuando el torque cambia de signo, el motor recorre el
      juego antes de volver a empujar la rueda (la rueda no recibe torque mientras tanto).
    - La friccion seca de la caja la pone MuJoCo (frictionloss de la articulacion).
    """

    def __init__(self, cfg):
        import config as _config
        p = _config.rueda(cfg)                        # hoja de datos del motor de rueda
        self.R = p["R"]
        self.ke = p["ke"]                             # V/(rad/s) en el eje de la rueda (= N*m/A)
        self.eta = p["eta"]
        self.v_rail = cfg["riel_ruedas_V"]
        # Tope de duty: con el firmware en C el tope lo pone balance.c (WHEEL_DUTY_MAX, hoy 950)
        # y Motor_SetSpeed deja llegar a 1000; antes se recortaba aqui a 900 (team_duty_max).
        if cfg.get("controlador") == "firmware_c":
            self.duty_max = 1.0
        else:
            self.duty_max = cfg["team_duty_max"] / 1000.0
        self.v_max = self.v_rail * self.duty_max
        self.drop0 = cfg["l298n_caida_base"]
        self.drop1 = cfg["l298n_caida_por_A"]
        self.i_max = cfg["l298n_corriente_max"]
        self.b2 = 0.5 * np.radians(cfg["rueda_juego_grados"])
        self.Jm = max(cfg["rueda_inercia_reflejada"], 1e-5)
        self.t_fric = p["fric"]
        self.pwm_modo = str(cfg.get("pwm_modo", "promedio")).lower()
        self.L = max(cfg.get("rueda_inductancia_H", 0.003), 1e-6)
        self.T_pwm = 1.0 / cfg.get("pwm_frecuencia_Hz", 5000)
        self.v_diodos = cfg.get("l298n_caida_diodos", 1.6)
        self.i_supply = 0.0
        self.reset()

    def reset(self):
        self.i_supply = 0.0
        self.applied = 0.0
        self.gap = 0.0          # posicion del motor respecto de la rueda dentro del juego (rad)
        self.vgap = 0.0
        self.i = 0.0
        self.duty = 0.0
        self.tau_out = 0.0

    # ---------------- modelo nominal (lo usan los controladores)
    def volts_for_torque(self, tau, omega):
        if abs(tau) < 1e-6:
            return 0.0
        i = tau / (self.eta * self.ke)
        v = i * (self.R + self.drop1) + self.ke * omega + np.sign(i) * self.drop0
        return float(np.clip(v, -self.v_max, self.v_max))

    def max_torque(self, omega, sign):
        v = sign * self.v_max
        i = (v - self.ke * omega - np.sign(v) * self.drop0) / (self.R + self.drop1)
        if np.sign(i) != np.sign(sign):
            return 0.0
        if self.i_max > 0:
            i = float(np.clip(i, -self.i_max, self.i_max))
        return float(self.eta * self.ke * i)

    # ---------------- planta
    def step(self, v_cmd, omega_wheel, v_rail, dt):
        """Devuelve el torque sobre la rueda (N*m). v_rail = voltaje real del riel (0 si no hay energia)."""
        if v_rail <= 0.5:
            self.i, self.duty = 0.0, 0.0
            applied = 0.0
        else:
            self.duty = min(abs(v_cmd) / v_rail, self.duty_max)
            applied = np.sign(v_cmd) * self.duty * v_rail
        self.applied = applied
        w_m = omega_wheel + self.vgap
        if self.pwm_modo == "en_coast":
            self.i, self.i_supply = self._en_coast(np.sign(v_cmd), self.duty, v_rail, self.ke * w_m)
        else:
            drive = applied - self.ke * w_m
            if self.duty <= 0.0 or abs(drive) <= self.drop0:
                self.i = 0.0                   # puente apagado o por debajo de la caida de los transistores
            else:
                self.i = (drive - np.sign(drive) * self.drop0) / (self.R + self.drop1)
            self.i_supply = max(0.0, self.duty * self.i * np.sign(self.applied))
        if self.i_max > 0:                     # opcional: el L298N real no limita corriente
            self.i = float(np.clip(self.i, -self.i_max, self.i_max))
        tau = self.eta * self.ke * self.i
        self.tau_out = self._backlash(tau, dt)
        return self.tau_out

    def _backlash(self, tau, dt):
        b2 = self.b2
        if b2 <= 0.0:
            return tau
        if (self.gap >= b2 - 1e-9 and tau >= 0.0) or (self.gap <= -b2 + 1e-9 and tau <= 0.0):
            self.vgap = 0.0
            return tau
        # el motor viaja dentro del juego: la rueda no recibe torque
        self.vgap += tau / self.Jm * dt
        self.gap += self.vgap * dt
        if self.gap >= b2:
            self.gap, self.vgap = b2, 0.0
        elif self.gap <= -b2:
            self.gap, self.vgap = -b2, 0.0
        return 0.0

    def _en_coast(self, sgn, d, vs, emf):
        """PWM en el pin EN del L298N (decaimiento rapido por los diodos en el tiempo apagado).
        Corriente promedio de un periodo de PWM en regimen periodico. Devuelve
        (corriente del motor con signo, corriente promedio que sale del riel)."""
        if d <= 0.0 or sgn == 0.0 or vs <= 0.5:
            return 0.0, 0.0
        T, L = self.T_pwm, self.L
        R_on, R_off = self.R + self.drop1, self.R
        e = sgn * emf                                   # fuerza contraelectromotriz en el sentido pedido
        x_on = (vs - self.drop0 - e) / R_on             # hacia donde va la corriente con el puente prendido
        x_off = (-(vs + self.v_diodos) - e) / R_off     # ... y con el puente suelto (por los diodos)
        if x_on <= 0.0:
            return 0.0, 0.0                             # el motor va mas rapido que lo que empuja el duty: no frena
        t_on, t_off = d * T, (1.0 - d) * T
        tau_on, tau_off = L / R_on, L / R_off
        a, b = np.exp(-t_on / tau_on), np.exp(-t_off / tau_off)
        x0 = (x_off * (1.0 - b) + b * x_on * (1.0 - a)) / (1.0 - a * b) if a * b < 1.0 else 0.0
        if x0 > 0.0 and x_off < 0.0:                    # modo continuo: nunca llega a cero
            x1 = x_on + (x0 - x_on) * a
            q_on = x_on * t_on + (x0 - x_on) * tau_on * (1.0 - a)
            q_off = x_off * t_off + (x1 - x_off) * tau_off * (1.0 - b)
        else:                                           # modo discontinuo: arranca de cero cada periodo
            x1 = x_on * (1.0 - a)
            q_on = x_on * (t_on - tau_on * (1.0 - a))
            if x_off < 0.0:
                t_z = min(t_off, tau_off * np.log((x1 - x_off) / (-x_off)))
                q_off = x_off * t_z + (x1 - x_off) * tau_off * (1.0 - np.exp(-t_z / tau_off))
            else:
                q_off = x1 * t_off
        x_avg = (q_on + q_off) / T
        i_riel = (q_on - q_off) / T                      # en el tiempo apagado la corriente vuelve al riel
        return float(sgn * x_avg), float(max(0.0, i_riel))

    def supply_current(self):
        """Corriente promedio que sale del riel de 24 V (solo cuando el motor consume)."""
        return self.i_supply


class WheelRS05:
    """Rueda movida por un RobStride 05 (version futura). Misma interfaz que WheelDrive para
    el robot y los controladores. El RS05 recibe por CAN un torque o una velocidad con
    ganancia kd (modo MIT); se alimenta directo de la bateria."""

    def __init__(self, cfg):
        self.act = RobStride01(cfg, "rs05")
        self.v_rail = 36.0                      # bus nominal (referencia)
        self.w_nl = self.act.w36
        self.ke = self.v_rail / self.w_nl       # asi v_max / ke = velocidad sin carga
        self.v_max = self.v_rail
        self.R = 2 * self.act.r_ph
        self.eta = 1.0
        self.t_fric = cfg["rs05_friccion"]
        self.peak = self.act.peak
        self.v_mit = cfg["rs05_vel_max_mit"]
        self.reset()

    def reset(self):
        self.gap = 0.0                          # juego de la caja planetaria: no publicado
        self.vgap = 0.0
        self.i = 0.0
        self.duty = 0.0
        self.applied = 0.0
        self.tau_out = 0.0
        self.p = 0.0

    def max_torque(self, omega, sign):
        if sign * omega > 0:
            return float(self.peak * max(0.0, 1.0 - abs(omega) / self.w_nl))
        return float(self.peak)

    def volts_for_torque(self, tau, omega):     # no se usa con RS05 (se manda torque)
        return 0.0

    def step_cmd(self, mode, tau_des, vel_des, kd, omega, v_bus, powered):
        vel_des = float(np.clip(vel_des, -self.v_mit, self.v_mit))   # el protocolo MIT no codifica mas
        if mode == "velocity":          # MIT: kd*(v_des - v) + torque de feed-forward (tau_des)
            tau = self.act.torque(0.0, omega, 0.0, 0.0, 0.0, kd * (vel_des - omega) + tau_des, self.peak, v_bus)
        else:
            tau = self.act.torque(0.0, omega, 0.0, 0.0, 0.0, tau_des, self.peak, v_bus)
        self.tau_out = tau
        self.i = self.act.current_rms(tau)
        self.p = self.act.power(tau, omega, powered)
        return tau

    def supply_current(self):
        return 0.0                              # no usa el riel de 24 V


def wheel_motor(cfg):
    """El motor de rueda que corresponde a la configuracion (actual o RobStride 05)."""
    import config as _config
    return WheelRS05(cfg) if _config.es_rs05(cfg) else WheelDrive(cfg)


def wheel_joint_params(cfg):
    """(friccion seca, inercia reflejada) de la articulacion de la rueda en MuJoCo."""
    import config as _config
    if _config.es_rs05(cfg):
        return cfg["rs05_friccion"], cfg["rs05_inercia_reflejada"]
    return _config.rueda(cfg)["fric"], cfg["rueda_inercia_reflejada"]
