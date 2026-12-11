"""
prueba_ruedas.py - La misma prueba de escalones del PI de rueda que el firmware hace con
WHEEL_TUNE 1, pero en la simulacion, para compararla con la del robot real.

El robot queda SOSTENIDO en el aire (ruedas sin tocar el piso), igual que en la prueba real.
Se compila su balance.c con WHEEL_TUNE=1: velocidad pedida 0, +3, 0, -3 rad/s, 1 s cada una.
Se guarda un CSV con el mismo formato que imprime print_tune() por USB:
    t_ms, v_cmd x100, v_meas x100, effort (PWM por mil)

  python prueba_ruedas.py                              su firmware de GitHub (WHEEL_KP/KI de balance.h)
  python prueba_ruedas.py --real log_robot.csv         + superpone el log del robot real
  python prueba_ruedas.py --set WHEEL_KP=300 --set WHEEL_KI=600     otras ganancias
  python prueba_ruedas.py --segundos 12

Para el log real: WHEEL_TUNE 1 en balance.h, flashear, sostener el robot con las ruedas en el
aire y guardar lo que imprime el USB (SerialPlot, o  cat /dev/cu.usbmodem* > log_robot.csv).
Si la simulacion y el robot no coinciden, lo que esta mal es el modelo del motor de rueda
(config.py: rueda_*, l298n_*), no el firmware.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import config as config_mod  # noqa: E402
from robot import Robot  # noqa: E402


def leer_log_real(archivo):
    """Lineas 't_ms,v_cmd*100,v_meas*100,effort,...' de print_tune(). Ignora todo lo demas."""
    filas = []
    for linea in open(archivo, errors="ignore"):
        p = linea.strip().split(",")
        if len(p) < 4:
            continue
        try:
            filas.append([float(p[0]), float(p[1]) / 100, float(p[2]) / 100, float(p[3])])
        except ValueError:
            continue
    if not filas:
        sys.exit(f"{archivo}: no encontre lineas 't_ms,v_cmd,v_meas,effort' (formato de print_tune)")
    a = np.array(filas)
    a[:, 0] = (a[:, 0] - a[0, 0]) / 1000.0
    return a


def alinear(a):
    """Tiempo 0 = primer escalon hacia +STEP (asi se comparan aunque el log empiece en otro momento)."""
    i = np.argmax(a[:, 1] > 0.5)
    b = a.copy()
    b[:, 0] -= a[i, 0]
    return b


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", help="log del robot real (salida USB con WHEEL_TUNE 1)")
    ap.add_argument("--segundos", type=float, default=9.0)
    ap.add_argument("--altura_aire", type=float, default=0.10, help="cuanto se levanta el robot (m)")
    ap.add_argument("--perfil", default="real", choices=["real", "propuesta"],
                    help="real (el robot de hoy) o propuesta (las ruedas RS05 del v2 no usan esta prueba)")
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args()

    cfg = config_mod.apply_overrides(config_mod.aplicar_perfil(dict(config_mod.CONFIG), args.perfil), args.set)
    if cfg.get("controlador") != "firmware_c":
        sys.exit("prueba_ruedas.py necesita controlador = 'firmware_c' (su balance.c compilado).")
    fd = dict(cfg.get("firmware_defines") or {})
    fd["WHEEL_TUNE"] = 1
    cfg["firmware_defines"] = fd
    r = Robot(cfg)
    r.reset(None, use_commands=False)

    # Sostenerlo en el aire: la base (freejoint) queda fija; ruedas y caderas se mueven libres.
    q0 = r.d.qpos[:7].copy()
    q0[2] += args.altura_aire
    r.d.qpos[:7] = q0
    r.d.qvel[:6] = 0.0

    D = {k: v.rstrip("fFuU") for k, v in r.ctrl.D.items()}
    print(f"WHEEL_KP {D['WHEEL_KP']}  WHEEL_KI {D['WHEEL_KI']}  SPEED_ALPHA {D['SPEED_ALPHA']}  "
          f"WHEEL_DUTY_MAX {D['WHEEL_DUTY_MAX']}  escalon {D['WHEEL_TUNE_STEP']} rad/s cada {D['WHEEL_TUNE_HOLD_S']} s")
    log, siguiente = [], 0.0
    while r.d.time < args.segundos:
        r.d.qpos[:7] = q0
        r.d.qvel[:6] = 0.0
        r.step()
        if r.d.time >= siguiente:                       # WHEEL_TUNE_LOG_MS = 20 ms
            siguiente += 0.020
            c = r.ctrl.cmd
            i_rueda = float(getattr(r.wheels[0], "i", np.nan))
            log.append([r.d.time, c.v_cmd, c.v_meas, c.effort, i_rueda])
    sim = np.array(log)

    out = os.path.join(HERE, "resultados")
    os.makedirs(out, exist_ok=True)
    fcsv = os.path.join(out, "prueba_ruedas_sim.csv")
    with open(fcsv, "w") as f:
        for t, vc, vm, e, _ in sim:
            f.write(f"{int(round(t * 1000))},{int(round(vc * 100))},{int(round(vm * 100))},{int(round(e))}\n")

    s = alinear(sim[:, :4])
    paso = float(D["WHEEL_TUNE_STEP"])
    m = (s[:, 0] > 0.5) & (s[:, 0] < 1.0)                # segunda mitad del escalon +STEP
    print(f"Simulacion: en el escalon de +{paso} rad/s la rueda llega a {s[m, 2].mean():.2f} rad/s "
          f"(ruido {s[m, 2].std():.2f}), esfuerzo medio {s[m, 3].mean():.0f} por mil, "
          f"saltos de esfuerzo {np.abs(np.diff(s[m, 3])).mean():.0f} por mil cada 20 ms")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    ax[0].plot(s[:, 0], s[:, 1], "k--", lw=1, label="v_cmd")
    ax[0].plot(s[:, 0], s[:, 2], "C0", lw=1.2, label="v_meas (simulation)")
    ax[1].plot(s[:, 0], s[:, 3], "C0", lw=1, label="effort (simulation)")
    if args.real:
        rr = alinear(leer_log_real(args.real))
        ax[0].plot(rr[:, 0], rr[:, 2], "C3", lw=1.2, label="v_meas (real robot)")
        ax[1].plot(rr[:, 0], rr[:, 3], "C3", lw=1, label="effort (real robot)")
        mr = (rr[:, 0] > 0.5) & (rr[:, 0] < 1.0)
        if mr.any():
            print(f"Robot real: en el escalon llega a {rr[mr, 2].mean():.2f} rad/s (ruido {rr[mr, 2].std():.2f}), "
                  f"esfuerzo medio {rr[mr, 3].mean():.0f} por mil")
    ax[0].set_ylabel("wheel speed (rad/s)")
    ax[1].set_ylabel("PWM effort (per-mille)")
    ax[1].set_xlabel("time from the first +step (s)")
    ax[0].set_title(f"Wheel PI step test, held in the air: WHEEL_KP {D['WHEEL_KP']}, WHEEL_KI {D['WHEEL_KI']}, "
                    f"SPEED_ALPHA {D['SPEED_ALPHA']}")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fpng = os.path.join(out, "prueba_ruedas.png")
    fig.savefig(fpng, dpi=120)
    print(f"Guardado: {fcsv}\n          {fpng}")


if __name__ == "__main__":
    main()
