"""
sim.py - Simulacion MuJoCo del robot bipedo con ruedas del Team 27 (sdp27).
El robot se controla SOLO con su firmware (balance.c traducido, ver controllers.py).

USO (desde esta carpeta):
  mjpython sim.py                       el robot se equilibra; tecla 7 = empujon (Mac: mjpython)
  mjpython sim.py --tour                prueba automatica: quieto y empujones
  python   sim.py --tour --record       graba resultados/demo.mp4 + graficas, sin ventana
  python   sim.py --simple              visor normal de MuJoCo (no necesita mjpython)
  python   sim.py --check               prueba rapida: carga el modelo y corre su firmware 6 s
  mjpython sim.py --escenario viento    agrega una condicion adversa (ver lista con --escenario ?)

Opciones:
  --set nombre=valor                    cambia cualquier parametro de config.py
                                        ej: --set masa_total_medida=4.2 --set rueda_version_V=24
  --ganancias archivo.json              ganancias de balance.h entrenadas con entrenar.py
  --camara lado | perspectiva           camara para --record
  --escenario NOMBRE                    viento, rafaga_frontal, alfombra, piso_mojado, pendiente_5,
                                        cables, umbral_puerta, bateria_baja, imu_desalineada, latencia,
                                        can_perdidas, masa_mas_20, bateria_atras, juego_caja, empujones
  --ideal                               sensores perfectos (el controlador ve la verdad)

TECLADO:
  7                       empujon (hacia la cara del robot)
  Mouse: doble clic en el robot y Ctrl + clic derecho arrastrando = empujarlo
  (su firmware no maneja, no gira ni cambia de altura, asi que no hay teclas para eso)
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

try:
    import mujoco
except ImportError as e:
    sys.exit(f"No se pudo importar MuJoCo: {e!r}\nPrueba:  pip install \"mujoco>=3.1,<4\"")

import config as config_mod
import controllers as C
import environment as E
import model_builder as mb
from robot import Robot, LOG_COLS



# ======================================================================
class Tour:
    """Prueba automatica para su firmware: quedarse quieto y aguantar empujones.
    Las fuerzas de los empujones son entradas de prueba (no vienen de ningun documento)."""

    def __init__(self, robot):
        self.r = robot
        self.phase = ""
        self.stage = 0
        self.t0 = 0.0
        self.done = False
        self.steps = [
            (5.0, "Balancing in place", None),
            (4.0, "Push toward the face (8 N, 0.15 s)", (8.0, 0.0)),
            (4.0, "Push toward the back (8 N, 0.15 s)", (-8.0, 0.0)),
            (4.0, "Stronger push toward the face (15 N, 0.15 s)", (15.0, 0.0)),
            (4.0, "Stronger push toward the back (15 N, 0.15 s)", (-15.0, 0.0)),
            (4.0, "Side push (8 N, 0.15 s)", (0.0, 8.0)),
            (5.0, "Balancing in place", None),
            (1.0, "Done", None),
        ]
        self.pushed = False

    def update(self):
        r, t = self.r, self.r.d.time
        if self.stage >= len(self.steps):
            self.done = True
            return
        dur, label, push = self.steps[self.stage]
        el = t - self.t0
        self.phase = f"{self.stage + 1}/{len(self.steps)}  {label}"
        if push is not None and not self.pushed and el >= 0.5:
            r.do_push(push, 0.15)
            self.pushed = True
        if el > dur:
            self.stage += 1
            self.t0 = t
            self.pushed = False


# ======================================================================
def add_line(scn, a, b, rgba, width=0.006):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                        np.array(rgba, dtype=np.float32))
    try:
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, np.array(a, float), np.array(b, float))
    except (AttributeError, TypeError):
        mujoco.mjv_makeConnector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, *a, *b)
    scn.ngeom += 1


def draw_paths(scn, robot, path=None, trail=None):
    if path is not None:
        for k in range(0, len(path) - 6, 6):
            add_line(scn, [*path[k], 0.003], [*path[k + 6], 0.003], [0.15, 0.15, 0.15, 0.9], 0.005)
    if trail is not None and len(trail) > 1:
        tr = trail[:: max(1, len(trail) // 200)]
        for k in range(len(tr) - 1):
            add_line(scn, [*tr[k], 0.004], [*tr[k + 1], 0.004], [0.9, 0.25, 0.2, 0.9], 0.006)


# ======================================================================
def _sufijo(robot):
    """Para no pisar archivos: agrega el escenario al nombre (demo_equipo_viento.mp4)."""
    name = getattr(robot, "scenario_name", None)
    perfil = robot.cfg_nom.get("perfil", "real")
    return f"_{perfil}" + (f"_{name}" if name else "")


def save_results(robot, tag, path=None):
    out_dir = os.path.join(HERE, "resultados")
    os.makedirs(out_dir, exist_ok=True)
    if not robot.log:
        return
    L = np.array(robot.log)
    np.savetxt(os.path.join(out_dir, f"datos_{tag}.csv"), L, delimiter=",", header=LOG_COLS, comments="", fmt="%.5f")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib no esta instalado: guarde solo el CSV.")
        return
    cfg, motor = robot.cfg_nom, robot.motor
    t = L[:, 0]
    fig, ax = plt.subplots(4, 2, figsize=(14, 14))
    ax = ax.ravel()
    ax[0].plot(t, L[:, 4], label="inclinacion del CoM sobre las ruedas (verdad)")
    ax[0].plot(t, L[:, 3], label="pitch del chasis (verdad)", alpha=0.7)
    ax[0].plot(t, L[:, 22], label="pitch que mide el BNO085", alpha=0.6, lw=0.8)
    ax[0].plot(t, L[:, 5], label="roll del chasis", alpha=0.7)
    ax[0].set_ylabel("grados"); ax[0].set_title("Inclinacion"); ax[0].legend(fontsize=8)
    ax[1].plot(t, L[:, 6], label="velocidad real")
    ax[1].plot(t, L[:, 7], "--", label="velocidad pedida")
    ax[1].axhline(cfg["vel_max"], color="gray", ls=":", label="especificacion 0.44 m/s")
    ax[1].set_ylabel("m/s"); ax[1].set_title("Velocidad"); ax[1].legend(fontsize=8)
    ax[2].plot(t, L[:, 10], label="rueda izq."); ax[2].plot(t, L[:, 11], label="rueda der.")
    stall = motor.max_torque(0.0, 1)
    ax[2].axhline(stall, color="r", ls=":", label=f"maximo del motor: {stall:.2f} N*m")
    ax[2].axhline(-stall, color="r", ls=":")
    ax[2].set_ylabel("N*m"); ax[2].set_title("Torque de las ruedas"); ax[2].legend(fontsize=8)
    ax[3].plot(t, L[:, 12], label="cadera izq."); ax[3].plot(t, L[:, 13], label="cadera der.")
    ax[3].axhline(cfg["cadera_torque_max"], color="r", ls=":", label="limite configurado")
    ax[3].axhline(6.0, color="orange", ls=":", label="nominal continuo RS01 (6 N*m)")
    ax[3].axhline(-cfg["cadera_torque_max"], color="r", ls=":")
    ax[3].set_ylabel("N*m"); ax[3].set_title("Torque de las caderas (RobStride 01)"); ax[3].legend(fontsize=8)
    ax[4].plot(t, L[:, 18], label="corriente de bateria")
    ax[4].axhline(cfg["fusible_A"], color="orange", ls=":", label=f"fusible {cfg['fusible_A']:.0f} A (nominal)")
    ax[4].axhline(cfg["fusible_A"] * cfg["fusible_factor_fusion"], color="r", ls=":", label="se funde por encima")
    ax4b = ax[4].twinx(); ax4b.plot(t, L[:, 19], color="purple", alpha=0.5, label="calor del fusible (1 = se quema)")
    ax4b.set_ylim(0, 1.2); ax4b.legend(loc="upper right", fontsize=8)
    ax[4].set_ylabel("A"); ax[4].set_title("Bateria y fusible"); ax[4].legend(loc="upper left", fontsize=8)
    ax[5].plot(t, L[:, 17]); ax[5].axhline(cfg["bateria_corte_V"], color="r", ls=":", label="corte del BMS")
    ax[5].set_ylabel("V"); ax[5].set_title("Voltaje de bateria"); ax[5].legend(fontsize=8)
    ax[6].plot(t, L[:, 9]); ax[6].set_ylabel("m"); ax[6].set_title("Altura del chasis"); ax[6].set_xlabel("s")
    if path is not None:
        ax[7].plot(path[:, 0], path[:, 1], "k--", label="Target Trajectory")
    ax[7].plot(L[:, 1], L[:, 2], color="#d9534f", label="Actual Trajectory")
    ax[7].set_aspect("equal"); ax[7].set_title("Trayectoria (vista de arriba)"); ax[7].legend(fontsize=8)
    ax[7].set_xlabel("x (m)"); ax[7].set_ylabel("y (m)")
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle(f"sdp27 - controlador {robot.ctrl.name} - {robot.power_state()}")
    fig.tight_layout()
    f = os.path.join(out_dir, f"graficas_{tag}.png")
    fig.savefig(f, dpi=100)
    print("Graficas:", f)


# ======================================================================
def run_record(robot, tour, camera, fps=30, w=1280, h=720, tmax=120):
    try:
        import imageio.v2 as imageio
    except ImportError:
        sys.exit("Para grabar video instala:  pip install imageio imageio-ffmpeg")
    try:
        from PIL import Image, ImageDraw, ImageFont
        try:
            font = ImageFont.load_default(size=30)
        except TypeError:
            font = ImageFont.load_default()
    except ImportError:
        Image = None
    out_dir = os.path.join(HERE, "resultados")
    os.makedirs(out_dir, exist_ok=True)
    fn = os.path.join(out_dir, f"demo_{robot.ctrl_kind}{_sufijo(robot)}.mp4")
    renderer = mujoco.Renderer(robot.m, h, w)
    writer = imageio.get_writer(fn, fps=fps, quality=8, macro_block_size=8)
    trail, next_frame = [], 0.0
    t_wall = time.time()
    while not tour.done and robot.d.time < tmax:
        tour.update()
        robot.step()
        if robot.d.time >= next_frame:
            next_frame += 1.0 / fps
            trail.append(robot.d.xpos[robot.b_ch][:2].copy())
            renderer.update_scene(robot.d, camera=camera)
            draw_paths(renderer.scene, robot, None, trail[::3])
            img = renderer.render()
            if Image is not None:
                im = Image.fromarray(img)
                dr = ImageDraw.Draw(im)
                dr.rectangle([0, 0, w, 50], fill=(255, 255, 255))
                dr.text((20, 8), f"{tour.phase}", fill=(20, 20, 20), font=font)
                dr.text((w - 330, 8), f"t = {robot.d.time:5.1f} s", fill=(90, 90, 90), font=font)
                pw = robot.power
                status = (f"bateria {pw.batt.v:4.1f} V  {pw.batt.i:4.2f} A   fusible {100 * pw.fuse.theta:3.0f} %"
                          if pw.on else robot.power_state())
                gt, gn, gv = ganancias(robot)
                caja = [w - 470, 60, w - 10, 60 + 26 * (len(gn) + 1) + 14]
                dr.rectangle(caja, fill=(255, 255, 255))
                dr.text((caja[0] + 10, caja[1] + 5), gt[:32], fill=(20, 20, 20), font=font)
                for i, (n, v) in enumerate(zip(gn, gv)):
                    dr.text((caja[0] + 10, caja[1] + 31 + 26 * i), f"{n:<10s} {v}", fill=(60, 60, 60), font=font)
                dr.rectangle([0, h - 44, w, h], fill=(255, 255, 255))
                dr.text((20, h - 40), status, fill=(200, 30, 30) if not pw.on else (60, 60, 60), font=font)
                img = np.asarray(im)
            writer.append_data(img)
            if int(robot.d.time * fps) % (fps * 5) == 0:
                print(f"  {robot.d.time:5.1f} s  {tour.phase}")
        if robot.fallen() or not robot.power.on:
            tour.phase = "SE CAYO" if robot.power.on else robot.power_state()
            for _ in range(int(1.5 * fps)):
                for _ in range(int(1 / fps / robot.m.opt.timestep)):
                    robot.step()
                renderer.update_scene(robot.d, camera=camera)
                writer.append_data(renderer.render())
            print(f"El robot se cayo en t = {robot.d.time:.1f} s")
            break
    writer.close()
    print(f"Video: {fn}  ({time.time() - t_wall:.0f} s de computo)")
    save_results(robot, f"{robot.ctrl_kind}_tour{_sufijo(robot)}", None)


def run_passive(robot, tour):
    import mujoco.viewer
    keys = {"push": False}

    def key_cb(key):
        if key == ord("7"):
            keys["push"] = True
            print("  empujon")

    try:
        viewer = mujoco.viewer.launch_passive(robot.m, robot.d, key_callback=key_cb)
    except RuntimeError as e:
        if "mjpython" in str(e):
            sys.exit("En Mac la ventana interactiva necesita mjpython:\n    mjpython sim.py " + " ".join(sys.argv[1:]) +
                     "\n(o usa:  python sim.py --simple   /   python sim.py --tour --record)")
        raise
    hud_ok = hasattr(viewer, "set_texts")
    with viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = robot.b_ch
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.8, 150, -15
        trail, next_draw, next_print = [], 0.0, 0.0
        wall0, sim0 = time.time(), robot.d.time
        rtf_wall, rtf_sim, rtf = time.time(), robot.d.time, 1.0
        announced = False
        if tour is None:
            print("Listo. Haz clic dentro de la ventana; tecla 7 = empujon.")
        while viewer.is_running():
            if tour is not None and tour.done and not announced:
                announced = True
                print("Fin del recorrido. El robot sigue equilibrandose; cierra la ventana para guardar las graficas.")
            with viewer.lock():
                d = robot.d
                if tour is None and keys["push"]:
                    keys["push"] = False
                    robot.do_push((12.0, 0.0))
                target = d.time + 1.0 / 60.0
                while d.time < target:
                    if tour is not None and not tour.done:
                        tour.update()
                    robot.step()
                if tour is not None and d.time >= next_draw:
                    next_draw = d.time + 0.25
                    trail.append(d.xpos[robot.b_ch][:2].copy())
                    viewer.user_scn.ngeom = 0
                    draw_paths(viewer.user_scn, robot, None, trail[-200:])
            if hud_ok:
                try:
                    st = robot.st
                    phase = (tour.phase + "\n") if tour is not None else ""
                    pw = robot.power
                    gt, gn, gv = ganancias(robot)
                    viewer.set_texts([
                        (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                         phase + "tilt\nspeed\nbattery\nfuse\nreal time",
                         ("\n" if phase else "") +
                         f"{np.degrees(st.pitch):+.1f} deg\n{st.v:+.2f} m/s\n"
                         f"{pw.batt.v:4.1f} V {pw.batt.i:4.2f} A\n"
                         f"{(str(round(100 * pw.fuse.theta)) + ' %') if pw.on else robot.power_state()}\nx{rtf:.2f}"),
                        (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPRIGHT,
                         gt + "\n" + "\n".join(gn), "\n" + "\n".join(gv)),
                    ])
                except Exception:
                    hud_ok = False
            viewer.sync()
            now = time.time()
            if now - rtf_wall > 1.0:
                rtf = (robot.d.time - rtf_sim) / (now - rtf_wall)
                rtf_wall, rtf_sim = now, robot.d.time
            if robot.d.time >= next_print:
                next_print = robot.d.time + 2.0
                ph = (tour.phase + "  ") if tour is not None else ""
                slow = "  (la simulacion va mas lenta que el tiempo real)" if rtf < 0.85 else ""
                pw = robot.power
                print(f"t={robot.d.time:5.1f}s  {ph}{robot.out.info}  | bat {pw.batt.v:4.1f} V {pw.batt.i:4.2f} A"
                      f"  fusible {100 * pw.fuse.theta:3.0f}%{'' if pw.on else '  ' + robot.power_state()}{slow}")
            ahead = (robot.d.time - sim0) - (time.time() - wall0)
            if ahead > 0:
                time.sleep(ahead)
            elif ahead < -0.25:                 # si nos atrasamos, no intentamos "alcanzar"
                wall0, sim0 = time.time(), robot.d.time
    save_results(robot, f"{robot.ctrl_kind}_{'tour' if tour else 'interactivo'}{_sufijo(robot)}", None)


def run_simple(robot, scen=None):
    """Visor normal de MuJoCo + deslizadores del panel Control (sin mjpython)."""
    import mujoco.viewer
    a = robot.a
    robot.d.ctrl[a["cmd_altura"]] = robot.cfg_nom["altura_inicial"]
    state = {"t_last": -1.0}

    def cb(m, d):
        try:
            if d.time < state["t_last"] - 1e-9:       # el usuario apreto "Reset"
                robot.reset(scen, use_commands=False)
                state["t_last"] = -1.0
            if d.time <= state["t_last"] + 1e-12:       # mj_forward sin avanzar el tiempo
                return
            state["t_last"] = d.time
            robot._record_truth()
            robot._scripted_inputs()                  # empujones del escenario (si hay)
            robot.control_tick()
            robot._apply_pending()
            robot._apply_hardware()
            robot.env.step(m.opt.timestep)
        except Exception as e:      # nunca romper el visor
            print("error en el control:", e)
            mujoco.set_mjcb_control(None)

    mujoco.set_mjcb_control(cb)
    print("Su firmware no maneja: los deslizadores cmd_* del panel Control no hacen nada.")
    print("Empujar: doble clic sobre el robot y luego Ctrl + clic derecho arrastrando.")
    mujoco.viewer.launch(robot.m, robot.d)
    mujoco.set_mjcb_control(None)


def run_check(cfg):
    print("MuJoCo", mujoco.__version__)
    cfg_eff = config_mod.aplicar_peso_medido(cfg)
    extra = (f"  (peso medido: masas no-datasheet x{cfg_eff['_factor_masas']:.3f})"
             if "_factor_masas" in cfg_eff else "")
    print(f"Masa total del modelo: {config_mod.total_mass(cfg_eff):.3f} kg{extra}")
    r = Robot(dict(cfg))
    mtot = float(r.m.body_mass[r.robot_bodies].sum())
    print(f"Modelo cargado: {r.m.nbody} cuerpos, {r.m.njnt} articulaciones, masa {mtot:.3f} kg")
    p = r.wip_params(0.0)
    print(f"  CoM a {p['l']*100:.1f} cm sobre el eje de las ruedas; masa sin ruedas {p['m_b']:.2f} kg")
    mujoco.mj_forward(r.m, r.d)
    n = r.d.nefc
    mask = r.d.efc_type[:n] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    gap = float(np.abs(r.d.efc_pos[:n][mask]).max()) if mask.any() else 0.0
    print(f"  error inicial del lazo de 4 barras: {gap*1000:.2f} mm")
    print("  Torque de cadera para sostener el robot quieto (modelo, por cadera):")
    for h in (0.12, 0.15, 0.20, 0.265, 0.30, 0.35, 0.37):
        q = r.leg.hip_q_for_height(h)
        dhdq = abs(float(np.interp(q, r.table["q"], r.table["dhdq"])))
        tau = 0.5 * r.wip_params(q)["m_b"] * 9.81 * dhdq
        print(f"    altura {h:.3f} m -> {tau:4.1f} N*m  ({tau / r.cfg_nom['rs01_kt']:3.1f} A de fase)")
    t0 = time.time()
    met = r.run_episode(dict(E.ESCENARIOS["nominal"]), duration=6.0, seed=1)
    wall = time.time() - t0
    res = "en pie" if met["exito"] else f"SE CAYO a los {met['t_caida']:.1f} s ({met['causa']})"
    print(f"  Su firmware (balance.c), 6 s simulados en {wall:4.1f} s: {res}. inclinacion rms "
          f"{met['incl_rms_deg']:.2f} deg, bateria {met['bateria_A_media']:.2f} A (max {met['bateria_A_max']:.2f}), "
          f"fusible al {100 * met['fusible_calor_max']:.0f} %")
    print("Modelo OK. El resultado de arriba es lo que predice la simulacion para su firmware.")


def ganancias(robot):
    """(titulo, nombres, valores) de las ganancias que esta usando el controlador del robot."""
    D = getattr(robot.ctrl, "D", None)
    if D is not None:                                    # firmware en C: los #define compilados
        fdir = robot.cfg_nom.get("firmware_dir") or "repo (GitHub)"
        if "WHEEL_RS05" in D and D["WHEEL_RS05"].strip() == "1":     # prototipo 2: ruedas RS05
            keys = ("BAL_KP", "BAL_KI", "BAL_KD", "WHEEL_RS05_KD", "WHEEL_RS05_KP", "SPEED_ALPHA", "BAL_VEL_K", "BAL_POS_K")
        else:
            keys = ("BAL_KP", "BAL_KI", "BAL_KD", "WHEEL_KP", "WHEEL_KI", "SPEED_ALPHA", "BAL_VEL_K", "BAL_POS_K")
        nombres = [k for k in keys if k in D]
        valores = [D[k].rstrip("fF") for k in nombres]
        usb = robot.cfg_nom.get("pid_usb")
        if usb is not None:                              # p= i= d= por USB (main.c)
            for k, v in zip(("BAL_KP", "BAL_KI", "BAL_KD"), usb):
                if k in nombres:
                    valores[nombres.index(k)] = f"{v} (USB)"
        ctrl = robot.ctrl
        sp = getattr(ctrl, "setpoint_deg", 0.0)
        real = getattr(ctrl, "setpoint_real_deg", None)
        nombres.append("setpoint")
        if real is not None:          # leido de main.c (s= del robot real), en el marco de la sim
            valores.append(f"{sp:+.2f} deg (main.c s={real:+.2f})")
        else:
            valores.append(f"{sp:+.2f} deg ({getattr(ctrl, 'setpoint_origen', 'config')})")
        nombres.append("armado")
        ea = robot.cfg_nom.get("error_armado_deg", 0.0)
        valores.append(robot.cfg_nom.get("armado", "nivel") + (f" {ea:+.2f} deg" if ea else ""))
        return f"{robot.cfg_nom.get('perfil', 'real')} | balance.h: {fdir}", nombres, valores
    c = robot.cfg_nom
    pares = (("BAL_KP", "team_bal_kp"), ("BAL_KI", "team_bal_ki"), ("BAL_KD", "team_bal_kd"),
             ("WHEEL_KP", "team_wheel_kp"), ("WHEEL_KI", "team_wheel_ki"),
             ("BAL_VEL_K", "team_vel_k"), ("BAL_POS_K", "team_pos_k"))
    return "controllers.py (Python)", [a for a, _ in pares], [f"{c.get(b, 0)}" for _, b in pares]


# ======================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tour", action="store_true")
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--segundos", type=float, default=20.0, help="duracion del video con --record sin --tour")
    ap.add_argument("--simple", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--camara", default="perspectiva")
    ap.add_argument("--escenario", default=None)
    ap.add_argument("--ganancias", default=None, help="JSON de entrenar.py con ganancias entrenadas")
    ap.add_argument("--ideal", action="store_true", help="sensores perfectos")
    ap.add_argument("--perfil", default="real", choices=list(config_mod.PERFILES),
                    help="real (el robot de hoy), propuesta o v2 (prototipo 2)")
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args()
    cfg = config_mod.apply_overrides(config_mod.aplicar_perfil(dict(config_mod.CONFIG), args.perfil), args.set)
    print(f"Perfil: {args.perfil} = {config_mod.PERFILES_DESC[args.perfil]}")
    if args.ideal:
        cfg["sensores_realistas"] = False
    if args.ganancias:
        import json
        with open(args.ganancias) as f:
            gdata = json.load(f)
        cfg.update(gdata["ganancias"])
        print(f"Ganancias de {args.ganancias}: " + ", ".join(f"{k}={v:.4g}" for k, v in gdata["ganancias"].items()))
    if args.check:
        return run_check(cfg)
    scen = None
    if args.escenario:
        if args.escenario not in E.ESCENARIOS:
            print("Escenarios disponibles:")
            for k, v in E.ESCENARIOS.items():
                print(f"  {k:16s} {v['desc']}")
            return
        scen = E.ESCENARIOS[args.escenario]
    robot = Robot(cfg)
    if scen is not None:
        robot.reset(scen, use_commands=False)
        robot.scenario_name = args.escenario
        print(f"Escenario: {args.escenario} - {scen['desc']}")
    mtot = float(robot.m.body_mass[robot.robot_bodies].sum())
    gt, gn, gv = ganancias(robot)
    print("Ganancias (" + gt + "): " + ", ".join(f"{n} {v}" for n, v in zip(gn, gv)))
    print(f"Controlador: {robot.ctrl.name}.  Masa total {mtot:.2f} kg.  "
          f"Sensores {'realistas' if cfg['sensores_realistas'] else 'ideales'}.  Fusible {cfg['fusible_A']} A.")
    if args.record:
        t = Tour(robot)
        if not args.tour:                     # --record solo: equilibrio sin empujones
            t.steps = [(args.segundos, "Balancing in place (no pushes)", None), (0.5, "Done", None)]
        return run_record(robot, t, args.camara)
    if args.simple:
        return run_simple(robot, scen)
    run_passive(robot, Tour(robot) if args.tour else None)


if __name__ == "__main__":
    main()
