"""
controllers.py - El controlador del robot: traduccion de su firmware
firmware/wheel_hip_imu_fused/Core/Src/balance.c + balance.h (commit ced57b6).

No hay ningun otro controlador. Las ganancias son las de balance.h (config.py, team_*).
Lo que NO esta traducido (y por que) esta en el docstring de TeamController.
"""
import numpy as np

import config as config_mod


class State:
    """Lo que mide el robot (o la simulacion) en cada ciclo de control."""
    __slots__ = ("t", "pitch", "pitch_rate", "roll", "roll_rate", "yaw", "yaw_rate",
                 "com_lean", "x", "y", "s", "v", "hip_q", "hip_qd", "wheel_q", "wheel_qd",
                 "airborne", "height")

    def __init__(self):
        for k in self.__slots__:
            setattr(self, k, 0.0)
        self.hip_q = np.zeros(2)
        self.hip_qd = np.zeros(2)
        self.wheel_q = np.zeros(2)
        self.wheel_qd = np.zeros(2)
        self.airborne = False


class Command:
    """Lo que piden el teclado, los deslizadores o el recorrido automatico."""

    def __init__(self, height):
        self.v = 0.0          # m/s
        self.yaw_rate = 0.0   # rad/s
        self.height = height  # m (altura del chasis)
        self.heading = None   # rad, si no es None mantiene ese rumbo
        self.lean = 0.0       # rad, inclinacion lateral pedida (+ = hacia la izquierda)


class Output:
    def __init__(self):
        self.wheel_volts = np.zeros(2)
        self.hip_tau = np.zeros(2)       # solo informativo
        self.hip_q_des = np.zeros(2)
        self.hip_kp = np.zeros(2)
        self.hip_kd = np.zeros(2)
        self.hip_ff = np.zeros(2)
        self.hip_tmax = None             # None = cadera_torque_max
        self.tau_wheel_des = np.zeros(2)
        self.wheel_mode = "volts"        # "volts" (L298N), "torque" o "velocity" (RobStride 05)
        self.wheel_vel_des = np.zeros(2)
        self.wheel_kd = 0.0
        self.info = ""


# ------------------------------------------------- controlador del equipo
class TeamController:
    """Traduccion directa de balance.c / balance.h (firmware del equipo, Balance_Step).
    Lazo de 200 Hz (BAL_PERIOD_US 5000):
      tilt -> PID (BAL_KP/KI/KD, limite BAL_V_MAX) -> velocidad de rueda pedida
      -> PI de rueda (WHEEL_KP/KI, limite WHEEL_DUTY_MAX, antiwindup igual al C)
      -> duty en por mil -> L298N.
    Encoder filtrado con SPEED_ALPHA, rampa de arranque WHEEL_RAMP_S, corte si |tilt| > BAL_FALL_RAD.
    Caderas: quietas en la postura con el PD del RobStride (HIP_KP_NM_PER_RAD, HIP_KD_NM_S_PER_RAD).
    El recorte de cadera de balance.c (HIP_KP, HIP_KD, HIP_TRIM_MAX) vale 0 en balance.h,
    asi que no hace nada y no se traduce. El firmware no maneja ni gira: ignora cmd.

    NO traducido (pasa antes de que corra Balance_Step, en main.c):
      - armado (BAL_ARM_RATE / BAL_ARM_HOLD_MS): la simulacion arranca ya armada y toma
        la inclinacion inicial como cero, que es lo que hace el armado;
      - el pulso de prueba de direccion de ruedas (WHEEL_PROBE_*) y WHEEL_START_DELAY_MS;
      - el timeout del IMU (BAL_IMU_TIMEOUT_MS).
    Rueda RobStride 05 (version futura, NO existe en su firmware): se manda la misma
    velocidad del PID como velocidad MIT con kd = rs05_rueda_kd (valor supuesto)."""

    def __init__(self, cfg, leg_table, motor):
        self.cfg = cfg
        self.motor = motor
        self.leg = leg_table
        self.name = "equipo (balance.c)"
        self.reset()

    def gains_dict(self):
        return {}

    def reset(self, hip_hold=None):
        self.pitch_i = 0.0
        self.wheel_i = 0.0
        self.speed_f = None
        self.ramp_s = 0.0
        self.prev_counts = None
        self.fault = False
        self.pitch_zero = None
        self.hip_hold = hip_hold
        self.counts0 = None

    def step(self, st, cmd, dt):
        c = self.cfg
        out = Output()
        if self.hip_hold is None:
            self.hip_hold = st.hip_q.copy()
        if self.pitch_zero is None:
            self.pitch_zero = st.pitch          # el armado guarda la pose quieta como cero
        for i in range(2):
            out.hip_q_des[i] = self.hip_hold[i]
            out.hip_kp[i], out.hip_kd[i] = c["cadera_kp"], c["cadera_kd"]

        # encoder: cuentas enteras, como el timer del STM32
        cpr = config_mod.cpr_rueda(c)
        counts = np.floor(st.wheel_q * cpr / (2 * np.pi))
        if self.prev_counts is None:
            self.prev_counts = counts
        speed = (counts - self.prev_counts) * (2 * np.pi / cpr) / dt
        self.prev_counts = counts

        err = st.pitch - self.pitch_zero
        if abs(err) > c["team_caida_rad"]:
            self.fault = True
        if self.fault:
            out.info = "CAIDA: el firmware corta las ruedas (|tilt| > 37 grados)"
            return out          # ruedas en vacio (0 V)

        if self.speed_f is None:
            self.speed_f = speed.copy()
        else:
            self.speed_f += c["team_speed_alpha"] * (speed - self.speed_f)
        self.ramp_s += dt
        ramp = min(self.ramp_s / c["team_rampa_s"], 1.0)
        allow_i = ramp >= 1.0
        vmax = c["team_bal_v_max"]
        dmax = c["team_duty_max"]

        # NUEVO: corrige el punto de equilibrio con la velocidad y la posicion del robot
        kv, kx = c["team_vel_k"], c["team_pos_k"]
        if kv or kx:
            r = c["radio_rueda"]
            if self.counts0 is None:
                self.counts0 = counts.copy()
            v_suelo = r * (float(np.mean(self.speed_f)) + st.pitch_rate)
            x_suelo = r * (float(np.mean(counts - self.counts0)) * 2 * np.pi / cpr + err)
            err = err + kv * v_suelo + kx * x_suelo

        kp, ki, kd = c["team_bal_kp"], c["team_bal_ki"], c["team_bal_kd"]
        v = kp * err + ki * self.pitch_i + kd * st.pitch_rate
        v_sat = float(np.clip(v, -vmax, vmax))
        if allow_i and ki > 0:
            if (-vmax < v_sat < vmax) or (err * v < 0):
                self.pitch_i += err * dt
            self.pitch_i = float(np.clip(self.pitch_i, -vmax / ki, vmax / ki))
        if config_mod.es_rs05(c):
            out.wheel_mode, out.wheel_kd = "velocity", c["rs05_rueda_kd"]
            out.wheel_vel_des[:] = v_sat * ramp
            out.info = f"tilt {np.degrees(err):5.1f} deg  rueda {v_sat:5.1f} rad/s (RS05)"
            return out
        fwd = 0.5 * (self.speed_f[0] + self.speed_f[1])
        wkp, wki = c["team_wheel_kp"], c["team_wheel_ki"]
        e2 = v_sat - fwd
        u = wkp * e2 + wki * self.wheel_i
        sat = float(np.clip(u, -dmax, dmax))
        if allow_i and wki > 0:
            if (-dmax < sat < dmax) or (e2 * u < 0):
                self.wheel_i += e2 * dt
            self.wheel_i = float(np.clip(self.wheel_i, -dmax / wki, dmax / wki))
        duty = np.array([sat * ramp, sat * ramp])
        out.wheel_volts[:] = duty / 1000.0 * self.motor.v_rail
        out.info = f"tilt {np.degrees(err):5.1f} deg  v_cmd {v_sat:5.1f} rad/s  duty {np.mean(duty):5.0f}"
        return out
