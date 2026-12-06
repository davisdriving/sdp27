"""
demo_lqr.py - DEMOSTRACION con el controlador LQR (lqr.py). NO es el firmware del equipo.

Mismo robot, motores, bateria, fusible, sensores y entorno que sim.py; solo cambia el
controlador. Sirve para mostrar lo que el robot podria hacer: avanzar, retroceder, girar,
cambiar de altura y saltar.

  mjpython demo_lqr.py                     recorrido automatico en ventana 3D
  python   demo_lqr.py --record            graba resultados/demo_lqr.mp4 + graficas
  mjpython demo_lqr.py --salto             solo los saltos
  mjpython demo_lqr.py --escenario viento  con una condicion adversa
  --set nombre=valor                       cambia config.py o los pesos de lqr.py (LQR_CFG)

Saltos y fusible: el salto pide ~15 A y el fusible de 2 A se quemaria. Por eso el
recorrido puentea el fusible SOLO durante los saltos y lo avisa (TOUR_SALTO_SIN_FUSIBLE).
"""
import argparse

import numpy as np

import config as config_mod
import environment as E
from lqr import LQR_CFG, LQRController
from robot import Robot
from sim import run_passive, run_record

TOUR_SALTO_SIN_FUSIBLE = True


class Tour:
    """Automatic demo: each maneuver the real robot could physically do. No pushes."""

    def __init__(self, robot, only_jump=False):
        self.r = robot
        self.phase = ""
        self.stage = 0
        self.t0 = 0.0
        self.path = None
        self.lqr = robot.ctrl_kind == "lqr"
        self.done = False
        h0 = robot.cfg["altura_inicial"]
        # (duration s, label, command function(el) -> dict)
        q = np.pi / 2 / 1.0          # 90 grados a 1 rad/s
        self.steps = [
            (2.5, "Balancing in place", {}),
            (3.5, "Go FORWARD", dict(v=0.35, heading=0.0)),
            (2.0, "Brake", dict(heading=0.0)),
            (3.5, "Go BACKWARD", dict(v=-0.30, heading=0.0)),
            (2.0, "Brake", dict(heading=0.0)),
            # lado derecho
            (q, "Turn RIGHT 90 deg", dict(yaw=-1.0)),
            (3.0, "...and go FORWARD", dict(v=0.30, heading=-np.pi / 2)),
            (2.0, "Brake", dict(heading=-np.pi / 2)),
            (q, "Turn LEFT 90 deg", dict(yaw=1.0)),
            (3.0, "...and go BACKWARD", dict(v=-0.30, heading=0.0)),
            (2.0, "Brake", dict(heading=0.0)),
            # lo mismo del otro lado
            (q, "Turn LEFT 90 deg", dict(yaw=1.0)),
            (3.0, "...and go FORWARD", dict(v=0.30, heading=np.pi / 2)),
            (2.0, "Brake", dict(heading=np.pi / 2)),
            (q, "Turn RIGHT 90 deg", dict(yaw=-1.0)),
            (3.0, "...and go BACKWARD", dict(v=-0.30, heading=0.0)),
            (2.0, "Brake", dict(heading=0.0)),
            # saltos
            (5.0, "JUMP", "jump"),
            (5.0, "JUMP again", "jump"),
            # altura mientras se mueve
            (8.0, "Lower and raise the chassis while going FORWARD", ("heightwave", 0.25)),
            (8.0, "Lower and raise the chassis while going BACKWARD", ("heightwave", -0.25)),
            (2.0, "Brake", dict(height=h0)),
            (1.5, "Done", {}),
        ]
        if only_jump:
            self.steps = [(2.5, "Balancing in place", {}), (5.0, "JUMP", "jump"),
                          (5.0, "JUMP again", "jump"), (2.0, "Done", {})]

    def update(self):
        r, cmd, t = self.r, self.r.cmd, self.r.d.time
        if self.stage >= len(self.steps):
            self.done = True
            return
        dur, label, spec = self.steps[self.stage]
        el = t - self.t0
        self.phase = f"{self.stage + 1}/{len(self.steps)}  {label}"
        h0 = r.cfg["altura_inicial"]
        cmd.v, cmd.yaw_rate, cmd.lean, cmd.jump = 0.0, 0.0, 0.0, False
        cmd.heading = None
        if cmd.height is None:
            cmd.height = h0
        if isinstance(spec, tuple) and spec[0] == "heightwave":
            cmd.v = spec[1]
            cmd.height = h0 - 0.11 * np.sin(2 * np.pi * 0.25 * el)   # baja hasta ~0.15 m y sube hasta ~0.37 m
            cmd.heading = 0.0
        elif spec == "twist":
            cmd.yaw_rate = 1.6 * np.sin(2 * np.pi * 0.6 * el)
        elif spec == "rock":
            cmd.lean = 0.20 * np.sin(2 * np.pi * 0.25 * el)
        elif spec == "jump":
            cmd.jump = el < 0.02
        else:                                   # pasos normales: un dict con v, yaw, height...
            cmd.v = spec.get("v", 0.0)
            cmd.yaw_rate = spec.get("yaw", 0.0)
            cmd.lean = spec.get("lean", 0.0)
            if "height" in spec:
                cmd.height = spec["height"]
            if "heading" in spec:
                cmd.heading = spec["heading"]
        # El salto pide ~15 A de pico a la bateria: con el fusible de 2 A se quemaria.
        # En la demo se puentea el fusible SOLO durante los saltos (TOUR_SALTO_SIN_FUSIBLE).
        fz = r.power.fuse
        if spec == "jump" and fz.rating > 0 and TOUR_SALTO_SIN_FUSIBLE:
            if fz.enabled:
                fz.enabled = False
                print(f"[demo] fusible de {fz.rating:.0f} A puenteado durante el salto (el salto pide ~15 A).")
            self.phase += f" ({fz.rating:.0f} A fuse bypassed)"
        elif fz.rating > 0 and not fz.enabled and not fz.blown:
            fz.enabled = True
        if el > dur:
            self.stage += 1
            self.t0 = t


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--salto", action="store_true")
    ap.add_argument("--camara", default="perspectiva")
    ap.add_argument("--escenario", default=None)
    ap.add_argument("--ideal", action="store_true")
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args()
    base = dict(config_mod.CONFIG)
    base.update(LQR_CFG)
    cfg = config_mod.apply_overrides(base, args.set)
    if args.ideal:
        cfg["sensores_realistas"] = False
    robot = Robot(cfg)
    robot.ctrl = LQRController(robot.cfg_nom, robot.table, robot.motor, robot.wip_params)
    robot.ctrl_kind = "lqr"
    scen = None
    if args.escenario:
        scen = E.ESCENARIOS[args.escenario]
        robot.scenario_name = args.escenario
    robot.reset(scen, use_commands=False)
    mtot = float(robot.m.body_mass[robot.robot_bodies].sum())
    print(f"DEMO LQR (no es su firmware).  Masa total {mtot:.2f} kg.  Fusible {cfg['fusible_A']} A.")
    tour = Tour(robot, args.salto)
    if args.record:
        return run_record(robot, tour, args.camara)
    run_passive(robot, tour)


if __name__ == "__main__":
    main()