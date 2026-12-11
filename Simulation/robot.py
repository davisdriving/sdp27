"""
robot.py - El robot simulado: modelo MuJoCo + hardware real + sensores + entorno + controlador.

Dos "verdades" separadas a proposito:
  - cfg_nom:   lo que el CONTROLADOR cree (config.py): masas de la tabla, motores nominales.
  - cfg_plant: lo que el ROBOT simulado realmente es en este episodio (config.py + escenario:
               masas distintas, IMU torcida, bateria baja, mas juego en la caja, etc.).
El controlador solo ve lo que miden los sensores (sensors.py), igual que el STM32.
"""
import collections
import sys

import numpy as np

try:
    import mujoco
except ImportError as e:
    sys.exit(f"No se pudo importar MuJoCo: {e!r}\nPrueba:  pip install \"mujoco>=3.1,<4\"")

import config as config_mod
import controllers as C
import environment as E
import hardware as H
import model_builder as mb
import sensors as S

LOG_COLS = ("t,x,y,pitch_chasis_deg,inclinacion_com_deg,roll_deg,v,v_ref,giro_rad_s,altura,"
            "tau_rueda_L,tau_rueda_R,tau_cadera_L,tau_cadera_R,volt_L,volt_R,en_el_aire,"
            "bateria_V,bateria_A,fusible_calor,carga,viento_ms,pitch_medido_deg,corriente_rueda_L,corriente_rueda_R")


class Robot:
    def __init__(self, cfg, ctrl_kind="equipo", seed=0, xml_path=None):
        self.cfg_nom = config_mod.aplicar_peso_medido(cfg)    # peso medido (si hay)
        self.cfg = self.cfg_nom                      # compatibilidad
        path, info = mb.build(self.cfg_nom, out_path=xml_path)
        try:
            self.m = mujoco.MjModel.from_xml_path(path)
        except Exception as e:
            sys.exit(f"MuJoCo no pudo cargar {path}:\n{e}")
        self.d = mujoco.MjData(self.m)
        self.leg = info["leg"]
        m = self.m
        bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        aid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        gid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
        self.b_ch = bid("chassis")
        self.b_wh = [bid("wheel_L"), bid("wheel_R")]
        self.g_wh_list = [gid("wheel_L"), gid("wheel_R")]
        self.g_wh = set(self.g_wh_list)
        self.j = {n: jid(n) for n in ["hip_L", "hip_R", "knee_L", "knee_R", "fhip_L", "fhip_R", "wheel_L", "wheel_R"]}
        self.qadr = {n: m.jnt_qposadr[j] for n, j in self.j.items()}
        self.vadr = {n: m.jnt_dofadr[j] for n, j in self.j.items()}
        self.a = {n: aid(n) for n in ["hip_L", "hip_R", "wheel_L", "wheel_R", "cmd_velocidad", "cmd_giro", "cmd_altura"]}
        self.robot_bodies = np.arange(1, m.nbody)
        self.Rg = np.eye(3)          # vertical de la gravedad (cambia en las pendientes)
        # valores nominales del modelo (para restaurarlos en cada reset)
        self._nom = dict(body_mass=m.body_mass.copy(), body_inertia=m.body_inertia.copy(),
                         body_ipos=m.body_ipos.copy(), dof_frictionloss=m.dof_frictionloss.copy(),
                         dof_armature=m.dof_armature.copy(), geom_friction=m.geom_friction.copy())

        # tabla altura <-> angulo de cadera (cinematica de la pierna)
        qs = np.linspace(-0.36, 0.34, 71)
        hs = np.array([self.leg.height_for_hip_q(q) for q in qs])
        self.table = dict(q=qs, h=hs, dhdq=np.gradient(hs, qs))
        self.nominal = self._nominal_tables()

        # modelo de motor que usan los controladores (nominal)
        self.motor = H.wheel_motor(self.cfg_nom)
        self.ctrl_kind = "equipo"
        self.ctrl = self._nuevo_controlador(self.cfg_nom)
        self.env = E.Environment(self)
        self.rng = np.random.default_rng(seed)
        self.buf = S.TruthBuffer(self.m.opt.timestep)
        self._row = np.zeros(S.NCOL)
        self._f6 = np.zeros(6)
        self.reset()

    def _nuevo_controlador(self, cfg):
        if cfg.get("controlador", "python") == "firmware_c":
            import firmware_sil
            return firmware_sil.MainC(cfg, self.table, self.motor)
        return C.TeamController(cfg, self.table, self.motor)

    def set_controller(self, updates=None, kind=None):
        """Reconstruye el controlador con otras ganancias (entrenar.py). El robot simulado no cambia."""
        for k, v in self._nom.items():               # el controlador se disena con el modelo nominal
            getattr(self.m, k)[:] = v
        cfg = dict(self.cfg_nom)
        cfg.update(updates or {})
        self.cfg_ctrl = cfg
        self.ctrl = self._nuevo_controlador(cfg)

    # ------------------------------------------------------------------ geometria
    def set_pose(self, d, height, z_extra=0.002):
        q = self.leg.hip_q_for_height(height)
        qh, qk, qf = self.leg.joints(mb.PHI0 - q)
        d.qpos[:] = self.m.qpos0
        d.qvel[:] = 0
        d.qpos[0:3] = [0, 0, height + z_extra]
        d.qpos[3:7] = [1, 0, 0, 0]
        for s in ("L", "R"):
            d.qpos[self.qadr["hip_" + s]] = qh
            d.qpos[self.qadr["knee_" + s]] = qk
            d.qpos[self.qadr["fhip_" + s]] = qf
        mujoco.mj_forward(self.m, d)

    def _com_lean(self, d):
        """Inclinacion del CoM (sin ruedas) sobre el eje de las ruedas, respecto de la gravedad."""
        m, Rg = self.m, self.Rg
        R = Rg.T @ d.xmat[self.b_ch].reshape(3, 3)
        yaw = np.arctan2(R[1, 0], R[0, 0])
        fwd = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        tot = float(m.body_mass[self.robot_bodies].sum())
        com = d.subtree_com[self.b_ch] * tot
        mw = 0.0
        for b in self.b_wh:
            com = com - m.body_mass[b] * d.xipos[b]
            mw += m.body_mass[b]
        com = com / (tot - mw)
        axle = 0.5 * (d.xpos[self.b_wh[0]] + d.xpos[self.b_wh[1]])
        dv = Rg.T @ (com - axle)
        return float(np.arctan2(dv @ fwd, dv[2]))

    def wip_params(self, q_hip):
        """Masa, altura del CoM e inercia del cuerpo (todo menos ruedas) para esa altura (modelo actual)."""
        m, d = self.m, mujoco.MjData(self.m)
        self.set_pose(d, self.leg.height_for_hip_q(q_hip), 0.0)
        wheels = set(self.b_wh)
        idx = [b for b in range(1, m.nbody) if b not in wheels]
        mass = np.array([m.body_mass[b] for b in idx])
        pos = np.array([d.xipos[b] for b in idx])
        com = (mass[:, None] * pos).sum(0) / mass.sum()
        Ib = 0.0
        for b, mm, p in zip(idx, mass, pos):
            R = d.ximat[b].reshape(3, 3)
            Iw = R @ np.diag(m.body_inertia[b]) @ R.T
            Ib += Iw[1, 1] + mm * ((p[0] - com[0]) ** 2 + (p[2] - com[2]) ** 2)
        axle = 0.5 * (d.xpos[self.b_wh[0]] + d.xpos[self.b_wh[1]])
        Iw = sum(m.body_inertia[b][1] for b in self.b_wh) + sum(m.dof_armature[self.vadr[w]] for w in ("wheel_L", "wheel_R"))
        return dict(m_b=float(mass.sum()), l=float(np.hypot(*(com - axle)[[0, 2]])), I_b=float(Ib),
                    m_w=float(sum(m.body_mass[b] for b in self.b_wh)), I_w=float(Iw), r=self.cfg_nom["radio_rueda"])

    def _nominal_tables(self):
        """Lo que el firmware necesitaria saber del modelo: inclinacion del CoM con el chasis
        nivelado (segun la altura) y la relacion rodilla/cadera."""
        d = mujoco.MjData(self.m)
        qg = np.linspace(-0.34, 0.32, 23)
        delta = []
        for q in qg:
            self.set_pose(d, self.leg.height_for_hip_q(q), 0.0)
            delta.append(self._com_lean(d))
        qk = np.array([self.leg.joints(mb.PHI0 - q)[1] for q in qg])
        return dict(r=self.cfg_nom["radio_rueda"], delta_q=qg, delta=np.array(delta),
                    dknee_q=qg, dknee=np.gradient(qk, qg), h_q=self.table["q"], h=self.table["h"])

    def start_balanced(self):
        """Inclina el chasis hasta que el CoM quede sobre las ruedas (como cuando uno
        sostiene el robot en su punto de equilibrio antes de soltarlo)."""
        d, r = self.d, self.cfg_nom["radio_rueda"]
        th = 0.0
        for _ in range(5):
            th -= self._com_lean(d)
            d.qpos[3:7] = [np.cos(th / 2), 0.0, np.sin(th / 2), 0.0]
            mujoco.mj_forward(self.m, d)
            axle = 0.5 * (d.xpos[self.b_wh[0]] + d.xpos[self.b_wh[1]])
            d.qpos[0] -= axle[0]
            d.qpos[2] += (r + 0.001) - axle[2]
            mujoco.mj_forward(self.m, d)

    # ------------------------------------------------------------------ reset
    def reset(self, scenario=None, seed=None, use_commands=True):
        sc = dict(scenario or {})
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.scenario = sc
        cp = dict(self.cfg_nom)
        cp.update(sc.get("cfg", {}))
        self.cfg_plant = cp
        m = self.m
        for k, v in self._nom.items():
            getattr(m, k)[:] = v
        # masas reales distintas de las que cree el controlador
        k = float(sc.get("masa_escala", 1.0))
        scale = np.full(m.nbody, k)
        if sc.get("masa_escala_partes"):
            scale *= self.rng.uniform(0.92, 1.08, m.nbody)
        scale[0] = 1.0
        m.body_mass[:] = self._nom["body_mass"] * scale
        m.body_inertia[:] = self._nom["body_inertia"] * scale[:, None]
        off = sc.get("bateria_offset")
        if off is not None:
            frac = config_mod.masa_bateria_robot(cp) / max(m.body_mass[self.b_ch], 1e-6)
            m.body_ipos[self.b_ch, 0] += frac * off[0]
            m.body_ipos[self.b_ch, 1] += frac * off[1]
        for w in ("wheel_L", "wheel_R"):
            m.dof_frictionloss[self.vadr[w]], m.dof_armature[self.vadr[w]] = H.wheel_joint_params(cp)
        self.env.reset(cp, sc, self.rng)
        self.Rg = S.rot_to_up(m.opt.gravity)
        # hardware y sensores del robot "real" de este episodio
        self.power = H.PowerSystem(cp)
        self.power.reset(cp["bateria_carga_inicial"])
        self.hips = [H.RobStride01(cp), H.RobStride01(cp)]
        self.wheels = [H.wheel_motor(cp), H.wheel_motor(cp)]
        self.sensors = S.SensorSuite(cp, self.nominal, self.rng, self.Rg)
        # pose y estado
        self.set_pose(self.d, cp["altura_inicial"])
        self.start_balanced()
        self.d.time = 0.0
        self.ctrl.reset()
        if hasattr(self.ctrl, "error_armado_extra"):   # firmware_sil: error al armarlo (escenario)
            self.ctrl.error_armado_extra = float(sc.get("error_armado_deg", 0.0))
        self.cmd = C.Command(cp["altura_inicial"])
        self.out = C.Output()
        q0 = self.leg.hip_q_for_height(cp["altura_inicial"])
        self.out.hip_q_des[:] = q0
        self.out.hip_kp[:] = cp["cadera_kp"]
        self.out.hip_kd[:] = cp["cadera_kd"]
        self.pending = collections.deque()
        self.next_ctrl = 0.0
        self.s_true = 0.0
        self.push = np.zeros(3)
        self.push_until = -1.0
        self.wheel_tau = np.zeros(2)
        self.hip_tau = np.zeros(2)
        self.rr = np.zeros(2)
        self.log = []
        self.commands = list(sc.get("comandos", [])) if use_commands else []
        self.cmd_idx = 0
        self.pushes = sorted(sc.get("empujones", []))
        self.push_idx = 0
        self.buf.reset()
        self._record_truth()
        self.st_true = self.measure_truth()
        self.st = self.st_true
        self.d.ctrl[self.a["cmd_altura"]] = cp["altura_inicial"]

    # ------------------------------------------------------------------ medicion
    def measure_truth(self):
        d = self.d
        st = C.State()
        R = d.xmat[self.b_ch].reshape(3, 3)
        axis = R[:, 1]
        R = self.Rg.T @ R                     # angulos respecto de la gravedad
        yaw = np.arctan2(R[1, 0], R[0, 0])
        fwd = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        left = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
        st.t = d.time
        st.yaw = yaw
        st.pitch = np.arctan2(R[:, 2] @ fwd, R[2, 2])
        st.roll = np.arcsin(np.clip(R[2, 1], -1, 1))
        w = R @ d.qvel[3:6]
        st.pitch_rate, st.yaw_rate, st.roll_rate = w @ left, w[2], w @ fwd
        st.com_lean = self._com_lean(d)
        st.v = float(np.mean([d.cvel[b][:3] @ axis for b in self.b_wh])) * self.cfg_nom["radio_rueda"]
        st.s = getattr(self, "s_true", 0.0)
        st.x, st.y = d.xpos[self.b_ch][0], d.xpos[self.b_ch][1]
        st.hip_q = np.array([d.qpos[self.qadr["hip_L"]], d.qpos[self.qadr["hip_R"]]])
        st.hip_qd = np.array([d.qvel[self.vadr["hip_L"]], d.qvel[self.vadr["hip_R"]]])
        st.wheel_q = np.array([d.qpos[self.qadr["wheel_L"]], d.qpos[self.qadr["wheel_R"]]])
        st.wheel_qd = np.array([d.qvel[self.vadr["wheel_L"]], d.qvel[self.vadr["wheel_R"]]])
        st.airborne = self._airborne()
        st.height = float(np.interp(np.mean(st.hip_q), self.table["q"], self.table["h"]))
        return st

    def _airborne(self):
        d = self.d
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 in self.g_wh or c.geom2 in self.g_wh:
                return False
        return True

    def _record_truth(self):
        d, r, q, v = self.d, self._row, self.d.qpos, self.d.qvel
        r[0] = d.time
        r[1:10] = d.xmat[self.b_ch]
        r[10:13] = v[0:3]
        r[13:16] = v[3:6]
        r[16] = q[self.qadr["hip_L"]]
        r[17] = q[self.qadr["hip_R"]]
        r[18] = v[self.vadr["hip_L"]]
        r[19] = v[self.vadr["hip_R"]]
        r[20] = q[self.qadr["wheel_L"]]
        r[21] = q[self.qadr["wheel_R"]]
        r[22] = v[self.vadr["wheel_L"]]
        r[23] = v[self.vadr["wheel_R"]]
        r[24] = self.wheels[0].gap
        r[25] = self.wheels[1].gap
        self.buf.push(r)

    # ------------------------------------------------------------------ control
    def control_tick(self):
        """Lazo de control a 200 Hz (como el firmware)."""
        d, cp = self.d, self.cfg_plant
        if d.time + 1e-9 < self.next_ctrl:
            return
        self.next_ctrl = d.time + self.cfg_nom["periodo_control"]
        self.st_true = self.measure_truth()
        self.s_true += self.st_true.v * self.cfg_nom["periodo_control"]
        self.st_true.s = self.s_true
        if cp["sensores_realistas"]:
            self.st = self.sensors.measure(d.time, self.buf, self.st_true.airborne,
                                           (self.st_true.x, self.st_true.y))
        else:
            self.st = self.st_true
        out = self.ctrl.step(self.st, self.cmd, self.cfg_nom["periodo_control"])
        self.pending.append((d.time + cp["retardo_actuacion_s"], out))
        if len(self.log) == 0 or d.time - self.log[-1][0] >= 0.02:
            self._log()

    def _apply_pending(self):
        t = self.d.time
        while self.pending and self.pending[0][0] <= t + 1e-9:
            new = self.pending.popleft()[1]
            p = self.cfg_plant["can_perdida"]
            if p > 0:                               # mensaje CAN perdido: el RobStride sigue con el anterior
                for i in range(2):
                    if self.rng.random() < p:
                        new.hip_q_des[i], new.hip_kp[i] = self.out.hip_q_des[i], self.out.hip_kp[i]
                        new.hip_kd[i], new.hip_ff[i] = self.out.hip_kd[i], self.out.hip_ff[i]
            self.out = new

    def _apply_hardware(self):
        d, o, cp, dt = self.d, self.out, self.cfg_plant, self.m.opt.timestep
        on = self.power.on
        v_bus, v24 = self.power.v_bus, self.power.rail24()
        wq = np.array([d.qvel[self.vadr["wheel_L"]], d.qvel[self.vadr["wheel_R"]]])
        self.rr = self.env.rolling_resistance(self.g_wh_list, wq, cp["radio_rueda"])
        i24 = 0.0
        p_hips = 0.0
        rs05 = isinstance(self.wheels[0], H.WheelRS05)
        for i, s in enumerate(("L", "R")):
            if rs05:                                   # RobStride 05: torque o velocidad por CAN
                tau = self.wheels[i].step_cmd(o.wheel_mode, o.tau_wheel_des[i], o.wheel_vel_des[i],
                                              o.wheel_kd, wq[i], v_bus, on)
                p_hips += self.wheels[i].p             # directo de la bateria
            else:                                      # motorreductor + L298N desde el riel de 24 V
                tau = self.wheels[i].step(o.wheel_volts[i], wq[i], v24, dt)
                i24 += self.wheels[i].supply_current()
            self.wheel_tau[i] = tau
            d.ctrl[self.a["wheel_" + s]] = tau + self.rr[i]
        lim = o.hip_tmax if o.hip_tmax is not None else cp["cadera_torque_max"]
        for i, s in enumerate(("L", "R")):
            q, qd = d.qpos[self.qadr["hip_" + s]], d.qvel[self.vadr["hip_" + s]]
            tau = self.hips[i].torque(q, qd, o.hip_q_des[i], o.hip_kp[i], o.hip_kd[i], o.hip_ff[i], lim, v_bus)
            self.hip_tau[i] = tau
            d.ctrl[self.a["hip_" + s]] = tau
            p_hips += self.hips[i].power(tau, qd, on)
        self.power.step(p_hips, i24, dt, d.time)
        if d.time < self.push_until:
            d.xfrc_applied[self.b_ch, :3] = self.push
        elif self.push_until > 0:
            d.xfrc_applied[self.b_ch, :3] = 0
            self.push_until = -1.0

    def _scripted_inputs(self):
        t = self.d.time
        while self.cmd_idx < len(self.commands) and self.commands[self.cmd_idx][0] <= t + 1e-9:
            _, v, w, h = self.commands[self.cmd_idx]
            self.cmd.v, self.cmd.yaw_rate = v, w
            if h is not None:
                self.cmd.height = h
            self.cmd_idx += 1
        while self.push_idx < len(self.pushes) and self.pushes[self.push_idx][0] <= t + 1e-9:
            _, fx, fy, dur = self.pushes[self.push_idx]
            self.do_push((fx, fy), dur)
            self.push_idx += 1

    def step(self):
        self._scripted_inputs()
        self.control_tick()
        self._apply_pending()
        self._apply_hardware()
        mujoco.mj_step(self.m, self.d)
        self._record_truth()
        self.env.step(self.m.opt.timestep)

    def do_push(self, force_xy, dur=0.15):
        R = self.d.xmat[self.b_ch].reshape(3, 3)
        yaw = np.arctan2(R[1, 0], R[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        self.push = np.array([c * force_xy[0] - s * force_xy[1], s * force_xy[0] + c * force_xy[1], 0.0])
        self.push_until = self.d.time + dur

    def fallen(self):
        st = self.st_true
        return abs(st.pitch) > 1.0 or self.d.xpos[self.b_ch][2] < 0.05

    def power_state(self):
        if self.power.fuse.blown:
            return f"FUSIBLE QUEMADO (t = {self.power.fuse.t_blow:.1f} s)"
        if self.power.batt.cut:
            return "BMS CORTO (bateria baja)"
        return "ok"

    # ------------------------------------------------------------------ log
    def _log(self):
        st, so = self.st_true, self.st
        pw = self.power
        wind = float(np.linalg.norm(self.m.opt.wind[:2]))
        self.log.append((self.d.time, st.x, st.y, np.degrees(st.pitch), np.degrees(st.com_lean),
                         np.degrees(st.roll), st.v, getattr(self.ctrl, "v_ref", 0.0), st.yaw_rate,
                         st.height, *self.wheel_tau, *self.hip_tau, *self.out.wheel_volts,
                         float(st.airborne), pw.batt.v, pw.batt.i, pw.fuse.theta, pw.batt.soc, wind,
                         np.degrees(so.pitch), self.wheels[0].i, self.wheels[1].i))

    # ------------------------------------------------------------------ episodios
    def run_episode(self, scenario, duration=10.0, seed=None, stop_on_fall=True):
        """Corre un episodio sin ventana y devuelve metricas (para evaluar.py y entrenar.py)."""
        self.reset(scenario, seed=seed)
        n = int(round(duration / self.m.opt.timestep))
        fell_t = None
        for _ in range(n):
            self.step()
            if self.fallen() or not self.power.on:
                if fell_t is None:
                    fell_t = self.d.time
                if stop_on_fall:
                    break
        return self.metrics(duration, fell_t)

    def metrics(self, duration, fell_t):
        L = np.array(self.log) if self.log else np.zeros((1, 25))
        ok = fell_t is None
        late = L[L[:, 0] > 1.0] if len(L) > 5 else L
        if len(late) == 0:
            late = L
        lean = late[:, 4]
        verr = late[:, 6] - late[:, 7]
        return dict(
            exito=ok,
            t_caida=None if ok else float(fell_t),
            causa=None if ok else ("energia: " + self.power_state() if not self.power.on else "se cayo"),
            incl_rms_deg=float(np.sqrt(np.mean(lean ** 2))),
            incl_max_deg=float(np.max(np.abs(L[:, 4]))),
            vel_err_rms=float(np.sqrt(np.mean(verr ** 2))),
            deriva_m=float(np.hypot(L[-1, 1] - L[0, 1], L[-1, 2] - L[0, 2])),
            bateria_A_max=float(np.max(L[:, 18])),
            bateria_A_media=float(np.mean(L[:, 18])),
            fusible_calor_max=float(self.power.fuse.theta_max),
            energia_Wh=float(self.power.batt.energy_J / 3600.0),
            corriente_rueda_max=float(np.max(np.abs(L[:, 23:25]))),
            corriente_rueda_media=float(np.mean(np.abs(L[:, 23]) + np.abs(L[:, 24]))),
        )
