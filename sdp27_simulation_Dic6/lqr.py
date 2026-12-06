"""
lqr.py - DEMOSTRACION: controlador LQR (NO es el firmware del equipo).

Equilibrio + avanzar/retroceder + girar + cambiar altura + saltar. Pide TORQUE a las
ruedas (el firmware del equipo pide velocidad). Solo lo usa demo_lqr.py; sim.py,
evaluar.py y entrenar.py siguen usando unicamente su balance.c.

Los pesos del LQR estan en LQR_CFG (abajo). Se pueden cambiar con --set en demo_lqr.py.
"""
import numpy as np

import config as config_mod
from controllers import Output

# Pesos y parametros del LQR (eleccion de diseno, no vienen de ningun documento)
LQR_CFG = {
    "lqr_q_posicion": 2.0,
    "lqr_q_inclinacion": 200.0,
    "lqr_q_velocidad": 2.0,
    "lqr_q_vel_inclinacion": 5.0,
    "lqr_r_torque": 4.0,
    "lqr_cadera_kp": 80.0,
    "lqr_cadera_kd": 4.0,
    "lqr_comp_friccion": 1.0,            # 1 = compensa la friccion de la caja de la rueda
    "salto_torque": 17.0,                # torque de cadera durante el impulso (pico del RS01)
}


# ---------------------------------------------------- LQR utilidades
def expm(M, terms=20):
    out = np.eye(M.shape[0])
    term = np.eye(M.shape[0])
    for k in range(1, terms):
        term = term @ M / k
        out = out + term
    return out


def dlqr(A, B, Q, R, iters=5000):
    P = Q.copy()
    for _ in range(iters):
        BtP = B.T @ P
        K = np.linalg.solve(R + BtP @ B, BtP @ A)
        Pn = Q + A.T @ P @ (A - B @ K)
        if np.max(np.abs(Pn - P)) < 1e-10 * max(1.0, np.max(np.abs(P))):
            P = Pn
            break
        P = Pn
    BtP = B.T @ P
    return np.linalg.solve(R + BtP @ B, BtP @ A)


def wip_model(p, g=9.81):
    """Pendulo invertido sobre ruedas (plano). p: dict con m_b, l, I_b, m_w, I_w, r.
    Estado [x, theta, xdot, thetadot], entrada tau total en las ruedas."""
    mb, l, Ib, mw, Iw, r = p["m_b"], p["l"], p["I_b"], p["m_w"], p["I_w"], p["r"]
    M = np.array([[mb + mw + Iw / r ** 2, mb * l], [mb * l, Ib + mb * l ** 2]])
    Mi = np.linalg.inv(M)
    A = np.zeros((4, 4))
    A[0, 2] = A[1, 3] = 1.0
    A[2, 1] = Mi[0, 1] * mb * g * l
    A[3, 1] = Mi[1, 1] * mb * g * l
    B = np.zeros((4, 1))
    B[2, 0] = Mi[0, 0] / r - Mi[0, 1]
    B[3, 0] = Mi[1, 0] / r - Mi[1, 1]
    return A, B


def lqr_gain(p, cfg, dt):
    A, B = wip_model(p)
    n = 4
    big = np.zeros((n + 1, n + 1))
    big[:n, :n] = A * dt
    big[:n, n:] = B * dt
    E = expm(big)
    Ad, Bd = E[:n, :n], E[:n, n:]
    Q = np.diag([cfg["lqr_q_posicion"], cfg["lqr_q_inclinacion"],
                 cfg["lqr_q_velocidad"], cfg["lqr_q_vel_inclinacion"]])
    R = np.array([[cfg["lqr_r_torque"]]])
    return dlqr(Ad, Bd, Q, R).ravel()


class LQRController:
    """Equilibrio por LQR con ganancias segun la altura, mas:
    velocidad y giro comandados, altura con las caderas, nivelacion lateral
    con las dos caderas, inclinacion en las curvas y salto (experimental)."""

    name = "LQR"

    def __init__(self, cfg, leg_table, motor, wip_params_fn):
        """leg_table: dict con arrays 'h', 'q', 'dhdq' (altura vs angulo de cadera).
        wip_params_fn(q_hip) -> dict de parametros del pendulo para esa altura."""
        cfg = dict(LQR_CFG, **cfg)          # los valores de cfg (--set) ganan
        self.cfg = cfg
        self.motor = motor
        self.leg = leg_table
        dt = cfg["periodo_control"]
        self.q_grid = np.linspace(leg_table["q"].min(), leg_table["q"].max(), 9)
        self.params = [wip_params_fn(q) for q in self.q_grid]
        self.K_grid = np.array([lqr_gain(p, cfg, dt) for p in self.params])
        self.reset()

    def reset(self, *_):
        self.x_ref = None
        self.v_ref = 0.0
        self.h_ref = None
        self.roll_i = 0.0
        self.jump_phase = None
        self.jump_t = 0.0
        self.was_air = False
        self.lean_f = 0.0
        self.dh_f = 0.0
        self.yaw_i = 0.0
        self.yaw_rate_ref = 0.0

    def gains(self, q):
        q = float(np.clip(q, self.q_grid[0], self.q_grid[-1]))
        return np.array([np.interp(q, self.q_grid, self.K_grid[:, i]) for i in range(4)])

    def body_mass_at(self, q):
        return np.interp(q, self.q_grid, [p["m_b"] for p in self.params])

    def q_for_h(self, h):
        return float(np.interp(h, self.leg["h"], self.leg["q"]))

    def dhdq(self, q):
        return float(np.interp(q, self.leg["q"], self.leg["dhdq"]))

    def step(self, st, cmd, dt):
        c = self.cfg
        out = Output()
        r = c["radio_rueda"]
        yw = c["y_rueda"]

        # ---------- altura (limitada en velocidad) y salto
        h_min, h_max = self.leg["h"].min() + 0.01, self.leg["h"].max() - 0.01
        target_h = float(np.clip(cmd.height, h_min, h_max))
        if self.h_ref is None:
            self.h_ref = float(np.interp(np.mean(st.hip_q), self.leg["q"], self.leg["h"]))
        if cmd.jump and self.jump_phase is None and not st.airborne:
            self.jump_phase, self.jump_t = "agacharse", 0.0
            self.roll_i = 0.0
        jump_hip = None
        if self.jump_phase is not None:
            self.jump_t += dt
            if self.jump_phase == "agacharse":
                target_h = h_min + 0.02
                settled = abs(st.roll) < np.radians(3) and abs(st.pitch_rate) < 0.3 and abs(st.v) < 0.08
                if self.jump_t > 0.8 and settled:
                    self.jump_phase, self.jump_t = "impulso", 0.0
                    self.was_air = False
                elif self.jump_t > 3.0:               # no se calmo: cancelar
                    self.jump_phase = None
            elif self.jump_phase == "impulso":
                jump_hip = "push"
                if np.mean(st.hip_q) > self.leg["q"].max() - 0.08 or self.jump_t > 0.4:
                    self.jump_phase, self.jump_t = "vuelo", 0.0
            elif self.jump_phase == "vuelo":
                jump_hip = "flight"
                if st.airborne:
                    self.was_air = True
                if self.was_air and not st.airborne:
                    self.jump_phase, self.jump_t = "aterrizaje", 0.0
                elif not self.was_air and self.jump_t > 0.15:      # no llego a despegar
                    self.jump_phase, self.jump_t = "aterrizaje", 0.0
                elif self.jump_t > 1.5:
                    self.jump_phase, self.jump_t = "aterrizaje", 0.0
            elif self.jump_phase == "aterrizaje":
                jump_hip = "land"
                target_h = 0.22
                if self.jump_t > 0.8:
                    self.jump_phase = None
                    self.roll_i = 0.0
                    self.h_ref = float(np.interp(np.mean(st.hip_q), self.leg["q"], self.leg["h"]))
        rate = 0.6 if self.jump_phase == "agacharse" else 0.15
        self.h_ref += float(np.clip(target_h - self.h_ref, -rate * dt, rate * dt))

        # ---------- nivelacion lateral (roll), ladeo pedido e inclinacion en curvas
        # roll > 0 = lado izquierdo arriba. Ladeo a la izquierda = bajar la pierna izquierda.
        # el ladeo pedido cambia de a poco (antes era un escalon y las caderas daban un golpe)
        lean_cmd = float(np.clip(cmd.lean, -c["ladeo_max"], c["ladeo_max"]))
        self.lean_f += float(np.clip(lean_cmd - self.lean_f, -0.3 * dt, 0.3 * dt))
        roll_ref = -np.arctan2(st.v * st.yaw_rate, 9.81) * c["inclinacion_curvas"] - self.lean_f
        e_roll = st.roll - roll_ref
        if jump_hip is None:
            self.roll_i = float(np.clip(self.roll_i + 3.0 * e_roll * dt, -0.08, 0.08))
        dh = -yw * np.sin(roll_ref) + 0.5 * yw * e_roll + self.roll_i * yw
        if jump_hip is not None:
            dh = 0.0
        dh = float(np.clip(dh, -0.09, 0.09))
        self.dh_f += float(np.clip(dh - self.dh_f, -0.10 * dt, 0.10 * dt))   # max 10 cm/s por pierna
        dh = self.dh_f
        h_c = float(np.clip(self.h_ref, self.leg["h"].min() + abs(dh), self.leg["h"].max() - abs(dh)))
        q_mid = self.q_for_h(h_c)
        q_des = np.array([self.q_for_h(h_c - dh), self.q_for_h(h_c + dh)])
        out.hip_q_des[:] = q_des
        m_b = self.body_mass_at(q_mid)
        for i in range(2):
            ff = 0.5 * m_b * 9.81 * self.dhdq(st.hip_q[i])
            kp, kd, qd = c["lqr_cadera_kp"], c["lqr_cadera_kd"], q_des[i]
            if jump_hip == "push":
                # las dos piernas empujan JUNTAS: si una se adelanta (o el chasis se ladea),
                # se le quita torque a esa y se le da a la otra
                sync = (80.0 * (st.hip_q[0] - st.hip_q[1]) + 3.0 * (st.hip_qd[0] - st.hip_qd[1])
                        + 60.0 * st.roll + 4.0 * st.roll_rate)
                kp, kd = 0.0, 0.0
                base = 0.85 * c["salto_torque"]          # deja margen para corregir hacia arriba
                ff = base - sync if i == 0 else base + sync
                out.hip_tmax = c["salto_torque"]
            elif jump_hip == "flight":
                kp, kd, ff, qd = 40.0, 1.5, 0.0, self.q_for_h(0.24)
            elif jump_hip == "land":
                kp, kd = 60.0, 3.0
            out.hip_q_des[i], out.hip_kp[i], out.hip_kd[i], out.hip_ff[i] = qd, kp, kd, ff

        # ---------- velocidad de avance (con aceleracion limitada)
        v_cmd = float(np.clip(cmd.v, -c["vel_max"], c["vel_max"]))
        acc = c["aceleracion_max"]
        self.v_ref += float(np.clip(v_cmd - self.v_ref, -acc * dt, acc * dt))
        if self.x_ref is None:
            self.x_ref = st.s
        self.x_ref += self.v_ref * dt
        self.x_ref = float(np.clip(self.x_ref, st.s - 0.25, st.s + 0.25))

        # ---------- equilibrio LQR
        K = self.gains(np.mean(st.hip_q))
        err = np.array([st.s - self.x_ref, st.com_lean, st.v - self.v_ref, st.pitch_rate])
        tau = -float(K @ err)
        if jump_hip == "flight":
            tau = 0.0

        # ---------- giro
        if cmd.heading is not None:
            e_h = (cmd.heading - st.yaw + np.pi) % (2 * np.pi) - np.pi
            yaw_rate_ref = float(np.clip(2.5 * e_h, -c["giro_max"], c["giro_max"]))
        else:
            yaw_rate_ref = float(np.clip(cmd.yaw_rate, -c["giro_max"], c["giro_max"]))
        # Limite de giro: la rueda de afuera no puede pasar del ~70 % de la velocidad
        # maxima del motor, asi queda torque para el equilibrio.
        w_motor = self.motor.v_max / self.motor.ke
        margin = max(0.0, 0.7 * w_motor - abs(self.v_ref) / r)
        yaw_lim = margin * r / yw
        yaw_rate_ref = float(np.clip(yaw_rate_ref, -yaw_lim, yaw_lim))
        self.yaw_rate_ref = yaw_rate_ref
        e_y = yaw_rate_ref - st.yaw_rate
        self.yaw_i = float(np.clip(self.yaw_i + e_y * dt, -0.5, 0.5))
        dtau = 0.08 * e_y + 0.3 * self.yaw_i
        # el equilibrio tiene prioridad: el giro solo usa el torque que sobra
        t_avail = min(self.motor.max_torque(st.wheel_qd[0], np.sign(tau) or 1.0),
                      self.motor.max_torque(st.wheel_qd[1], np.sign(tau) or 1.0))
        dlim = max(0.0, abs(t_avail) - 0.5 * abs(tau))
        dtau = float(np.clip(dtau, -dlim, dlim))
        if jump_hip == "flight":
            dtau = 0.0
        tau_w = np.array([0.5 * tau - dtau, 0.5 * tau + dtau])

        # ---------- compensacion de la friccion seca de la caja (modelo nominal)
        fc = c["lqr_comp_friccion"] * self.motor.t_fric
        tau_cmd = tau_w + fc * np.tanh(np.asarray(st.wheel_qd) / 0.3)
        # ---------- torque -> voltaje del L298N (con el modelo del motor)
        for i in range(2):
            out.wheel_volts[i] = self.motor.volts_for_torque(tau_cmd[i], st.wheel_qd[i])
        if config_mod.es_rs05(c):                       # el RS05 recibe torque por CAN
            out.wheel_mode = "torque"
            out.tau_wheel_des[:] = tau_cmd
        out.tau_wheel_des[:] = tau_w
        phase = {"agacharse": "jump: crouch", "impulso": "jump: push", "vuelo": "jump: flight",
                 "aterrizaje": "jump: landing"}.get(self.jump_phase, "balance")
        out.info = (f"{phase}: inclin {np.degrees(st.com_lean):5.1f} deg  v {st.v:5.2f}/{self.v_ref:4.2f} m/s  "
                    f"altura {self.h_ref:4.2f} m")
        return out
