"""
sensors.py - Lo que el STM32 realmente "ve" (no la verdad de la simulacion):

  - BNO085: angulos y giroscopio con ruido, sesgo, desalineacion, latencia, 400 Hz,
    y error por aceleracion (la fusion confunde aceleracion con inclinacion).
  - Encoders de rueda: 2200 cuentas/vuelta, en el eje del MOTOR (antes del juego de la caja).
  - RobStride por CAN: posicion de 14 bits, respuesta leida un ciclo despues, perdidas.
  - Estimador: con eso arma el State que usan los controladores (incluye la inclinacion
    del centro de masa, calculada con el modelo NOMINAL, que puede no ser el real).

Sin dependencia de MuJoCo: Robot llena el buffer de "verdad" en cada paso de fisica.
"""
import numpy as np

from controllers import State

# columnas del buffer de verdad
_T, _R, _V, _W = 0, slice(1, 10), slice(10, 13), slice(13, 16)
_HQ, _HQD, _WQ, _WQD, _GAP = slice(16, 18), slice(18, 20), slice(20, 22), slice(22, 24), slice(24, 26)
NCOL = 26


def rot_to_up(gravity):
    """Rotacion que lleva el eje z del mundo a la vertical de la gravedad (en una pendiente
    la simulacion inclina la gravedad en vez del piso)."""
    up = -np.asarray(gravity, float)
    up = up / np.linalg.norm(up)
    ax = np.cross([0.0, 0.0, 1.0], up)
    s, c = np.linalg.norm(ax), up[2]
    if s < 1e-12:
        return np.eye(3)
    k = ax / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + s * K + (1 - c) * K @ K


def angles_from(row, Rg=None):
    """pitch (hacia adelante +), roll (lado izquierdo arriba +), yaw, y sus velocidades.
    Rg: angulos medidos respecto de la gravedad (como el IMU real), no del piso."""
    R = row[_R].reshape(3, 3)
    v = row[_V]
    if Rg is not None:
        R = Rg.T @ R
        v = Rg.T @ v
    yaw = np.arctan2(R[1, 0], R[0, 0])
    fwd = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    left = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
    pitch = np.arctan2(R[:, 2] @ fwd, R[2, 2])
    roll = np.arcsin(np.clip(R[2, 1], -1.0, 1.0))
    w = R @ row[_W]
    return pitch, roll, yaw, w @ left, w[2], w @ fwd, v @ fwd


class TruthBuffer:
    def __init__(self, dt, seconds=0.2):
        self.n = int(np.ceil(seconds / dt)) + 2
        self.buf = np.zeros((self.n, NCOL))
        self.dt = dt
        self.k = -1

    def reset(self):
        self.buf[:] = 0.0
        self.k = -1

    def push(self, row):
        self.k += 1
        self.buf[self.k % self.n] = row
        if self.k == 0:                       # al empezar, llenamos todo con el primer dato
            self.buf[:] = row

    def at(self, t_query):
        """Fila mas reciente con tiempo <= t_query."""
        back = int(round((self.buf[self.k % self.n, _T] - t_query) / self.dt))
        back = int(np.clip(back, 0, min(self.k, self.n - 1)))
        return self.buf[(self.k - back) % self.n]


class SensorSuite:
    def __init__(self, cfg, nominal, rng, Rg=None):
        """nominal: dict con 'r' (radio), 'delta_q', 'delta' (inclinacion del CoM con el chasis
        nivelado, segun altura) y 'dknee_q', 'dknee' (d rodilla / d cadera)."""
        self.cfg = cfg
        self.nom = nominal
        self.rng = rng
        self.cpr = cfg["encoder_cuentas_vuelta"]
        self.rs_q_res = 2 * 4 * np.pi / 65536.0          # RobStride: +-4*pi en 16 bits
        import config as _config
        self.rs05 = _config.es_rs05(cfg)
        self.Rg = Rg                                      # el IMU mide respecto de la gravedad
        self.reset()

    def reset(self):
        c, rng = self.cfg, self.rng
        self.mis = np.radians(c["imu_desalineacion_grados"])
        self.gbias = np.radians(c["imu_sesgo_gyro_dps"])
        self.prev_counts = None
        self.wspeed = np.zeros(2)
        self.hip_fb = None
        self.s = 0.0
        self.last_t = None

    # ------------------------------------------------------------------
    def measure(self, t, buf, airborne, xy):
        c, rng = self.cfg, self.rng
        st = State()
        st.t = t
        dtc = c["periodo_control"]
        # ---------------- IMU (retardo + muestreo, 200 Hz en el firmware)
        t_imu = np.floor((t - c["imu_latencia_s"]) / c["imu_periodo_s"]) * c["imu_periodo_s"]
        row = buf.at(t_imu)
        row_prev = buf.at(t_imu - 0.005)
        pitch, roll, yaw, prate, yrate, rrate, v_fwd = angles_from(row, self.Rg)
        v_prev = angles_from(row_prev, self.Rg)[6]
        a_fwd = (v_fwd - v_prev) / 0.005
        na, ng = np.radians(c["imu_ruido_grados"]), np.radians(c["imu_ruido_gyro_dps"])
        # El acelerometro solo corrige el angulo del Game Rotation Vector despacio (el giroscopio
        # manda en lo rapido): la fuga de aceleracion pasa por un filtro de imu_fuga_tau_s.
        # Antes era instantanea: con ruedas fuertes (RS05) eso solo creaba una oscilacion falsa.
        tau = c.get("imu_fuga_tau_s", 0.0)
        k = dtc / (tau + dtc) if tau > 0 else 1.0
        self.a_fuga = getattr(self, "a_fuga", 0.0) + k * (a_fwd - getattr(self, "a_fuga", 0.0))
        st.pitch = pitch + self.mis + na * rng.standard_normal() - c["imu_fuga_aceleracion"] * self.a_fuga / 9.81
        st.roll = roll + na * rng.standard_normal()
        st.yaw = yaw + np.radians(c["imu_deriva_yaw_dps"]) * t
        st.pitch_rate = prate + self.gbias + ng * rng.standard_normal()
        st.yaw_rate = yrate + ng * rng.standard_normal()
        st.roll_rate = rrate + ng * rng.standard_normal()
        # ---------------- ruedas con RobStride 05: posicion/velocidad por CAN (con retardo)
        if self.rs05:
            rowc = buf.at(t - c["can_latencia_s"])
            res = 2 * np.pi / c["rs05_cuentas_vuelta"]
            st.wheel_q = np.round(rowc[_WQ] / res) * res
            vm = c["rs05_vel_max_mit"]                    # la respuesta MIT satura en +-33 rad/s
            st.wheel_qd = np.clip(rowc[_WQD] + 0.01 * rng.standard_normal(2), -vm, vm)
        # ---------------- encoders de rueda (sin retardo, cuantizados, del lado del motor)
        now = buf.at(t)
        if not self.rs05:
            motor_angle = now[_WQ] + now[_GAP]
            counts = np.floor(motor_angle * self.cpr / (2 * np.pi))
            st.wheel_q = (counts + 0.5) * 2 * np.pi / self.cpr     # centro de la cuenta
            if self.prev_counts is None:
                self.prev_counts = counts
            raw = (counts - self.prev_counts) * 2 * np.pi / self.cpr / dtc
            self.prev_counts = counts
            self.wspeed += 0.5 * (raw - self.wspeed)           # mismo filtro que el firmware (alpha 0.5)
            st.wheel_qd = self.wspeed.copy()
        # ---------------- caderas por CAN (respuesta del ciclo anterior, 14 bits, perdidas)
        rowc = buf.at(t - c["can_latencia_s"])
        q = np.round(rowc[_HQ] / self.rs_q_res) * self.rs_q_res
        qd = rowc[_HQD] + 0.01 * rng.standard_normal(2)
        if self.hip_fb is None:
            self.hip_fb = [q.copy(), qd.copy()]
        for i in range(2):
            if rng.random() >= c["can_perdida"]:
                self.hip_fb[0][i], self.hip_fb[1][i] = q[i], qd[i]
        st.hip_q, st.hip_qd = self.hip_fb[0].copy(), self.hip_fb[1].copy()
        # ---------------- estimaciones
        qm, qdm = float(np.mean(st.hip_q)), float(np.mean(st.hip_qd))
        delta = float(np.interp(qm, self.nom["delta_q"], self.nom["delta"]))
        st.com_lean = st.pitch + delta
        dk = float(np.interp(qm, self.nom["dknee_q"], self.nom["dknee"]))
        st.v = self.nom["r"] * (float(np.mean(st.wheel_qd)) + st.pitch_rate - (1.0 + dk) * qdm)
        if self.last_t is not None:
            self.s += st.v * (t - self.last_t)
        self.last_t = t
        st.s = self.s
        st.airborne = airborne               # (privilegiado: el robot real lo deduciria del IMU)
        st.x, st.y = xy
        st.height = float(np.interp(qm, self.nom["h_q"], self.nom["h"]))
        return st
