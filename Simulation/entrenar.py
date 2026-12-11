"""
entrenar.py - Entrena los NUMEROS de su firmware (balance.h) para que el robot aguante condiciones adversas.
La estructura del controlador no cambia: es su balance.c. Solo se buscan mejores valores para
BAL_KP, BAL_KI, BAL_KD, WHEEL_KP, WHEEL_KI y HIP_KD_NM_S_PER_RAD.

Que hace: corre miles de episodios con el robot simulado (bateria, fusible de 2 A, motores
reales, IMU con ruido y retardo, juego en la caja, viento, superficies, pendientes, cables,
empujones, masas distintas a las del CAD...) y ajusta las ganancias con CMA-ES para que se
caiga lo menos posible, se incline poco, siga la velocidad pedida y no queme el fusible.
No es una red neuronal: el resultado son numeros que se cargan en el firmware.

  python entrenar.py --rapido                      # prueba corta de que todo anda (~3-5 min)
  python entrenar.py                               # entrenamiento completo
  python entrenar.py --generaciones 60 --episodios 12 --procesos 8
  python entrenar.py --intensidad 0.5              # condiciones menos duras
  python entrenar.py --continuar resultados/ganancias_equipo.json
  python entrenar.py --set fusible_A=3             # entrenar para otro hardware

Resultados en la carpeta resultados/:
  ganancias_equipo.json   -> sim.py --ganancias ...   y   evaluar.py --ganancias ...
  ganancias_equipo.h      -> los mismos #defines de balance.h con los numeros nuevos
  entrenamiento_equipo.csv / .png  -> curva de aprendizaje
Ctrl+C corta y guarda lo mejor que encontro hasta ese momento.
"""
import argparse
import csv
import datetime
import json
import os
import sys
import time

import numpy as np

import config as config_mod
import environment as E
from episodios import Evaluador

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "resultados")

# (clave en config.py, minimo, maximo, macro para el firmware, unidades)
PARAMETROS = {
    "equipo": [
        ("team_bal_kp", 1.0, 5000.0, "BAL_KP", "(rad/s de rueda) por rad de inclinacion"),
        ("team_bal_ki", 1.0, 5000.0, "BAL_KI", "(rad/s de rueda) por rad*s"),
        ("team_bal_kd", 0.1, 200.0, "BAL_KD", "(rad/s de rueda) por rad/s"),
        ("team_wheel_kp", 0.5, 1000.0, "WHEEL_KP", "duty (de 1000) por rad/s"),
        ("team_wheel_ki", 1.0, 5000.0, "WHEEL_KI", "duty por rad"),
        ("cadera_kd", 0.2, 15.0, "HIP_KD_NM_S_PER_RAD", "N*m*s/rad (Kd del RobStride)"),
    ],
}
RS05_RUEDA = ("rs05_rueda_kd", 0.02, 10.0, "RS05_WHEEL_KD", "N*m por rad/s (velocidad, modo MIT del RS05)")


def parametros(kind, cfg):
    """Con ruedas RS05 el PI de rueda (PWM) no existe: se entrena la ganancia de velocidad del RS05."""
    p = list(PARAMETROS[kind])
    if config_mod.es_rs05(cfg):
        p = [x for x in p if x[0] not in ("team_wheel_kp", "team_wheel_ki")]
        p.append(RS05_RUEDA)
    return p


NOMBRE = {"equipo": "equipo (balance.c)"}


# ======================================================================
class CMAES:
    """CMA-ES estandar (Hansen, 'The CMA Evolution Strategy: A Tutorial'), solo numpy."""

    def __init__(self, x0, sigma0, lam=None, lo=None, hi=None, seed=0):
        n = len(x0)
        self.n = n
        self.lam = int(lam or 4 + int(3 * np.log(n)))
        self.mu = self.lam // 2
        w = np.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1.0 / np.sum(self.w ** 2)
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        self.cmu = min(1 - self.c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.damps = 1 + 2 * max(0.0, np.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.chiN = np.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.lo, self.hi = lo, hi
        self.m = np.clip(np.array(x0, float), lo, hi) if lo is not None else np.array(x0, float)
        self.sigma = float(sigma0)
        self.pc = np.zeros(n)
        self.ps = np.zeros(n)
        self.C = np.eye(n)
        self.B = np.eye(n)
        self.D = np.ones(n)
        self.invsqrtC = np.eye(n)
        self.gen = 0
        self.rng = np.random.default_rng(seed)
        self._y = None

    def ask(self):
        z = self.rng.standard_normal((self.lam, self.n))
        x = self.m + self.sigma * (z * self.D) @ self.B.T
        if self.lo is not None:
            x = np.clip(x, self.lo, self.hi)          # reparacion: se usa el punto que se evalua
        self._y = (x - self.m) / self.sigma
        return x

    def tell(self, f):
        idx = np.argsort(f)
        y = self._y[idx[: self.mu]]
        yw = self.w @ y
        self.m = self.m + self.sigma * yw
        if self.lo is not None:
            self.m = np.clip(self.m, self.lo, self.hi)
        self.gen += 1
        self.ps = (1 - self.cs) * self.ps + np.sqrt(self.cs * (2 - self.cs) * self.mueff) * (self.invsqrtC @ yw)
        nps = np.linalg.norm(self.ps)
        hsig = nps / np.sqrt(1 - (1 - self.cs) ** (2 * self.gen)) / self.chiN < 1.4 + 2 / (self.n + 1)
        self.pc = (1 - self.cc) * self.pc + hsig * np.sqrt(self.cc * (2 - self.cc) * self.mueff) * yw
        rank_mu = (y.T * self.w) @ y
        self.C = ((1 - self.c1 - self.cmu) * self.C
                  + self.c1 * (np.outer(self.pc, self.pc) + (1 - hsig) * self.cc * (2 - self.cc) * self.C)
                  + self.cmu * rank_mu)
        self.sigma *= float(np.exp((self.cs / self.damps) * (nps / self.chiN - 1)))
        self.sigma = float(np.clip(self.sigma, 1e-3, 2.0))
        self.C = np.triu(self.C) + np.triu(self.C, 1).T
        d2, self.B = np.linalg.eigh(self.C)
        self.D = np.sqrt(np.maximum(d2, 1e-20))
        self.invsqrtC = self.B @ np.diag(1 / self.D) @ self.B.T


# ======================================================================
def maneja(sc, kind):
    if kind == "equipo":
        return False
    return any(abs(v) > 1e-6 or abs(w) > 1e-6 for _, v, w, _ in sc.get("comandos", []))


def costo(met, duracion, conduce):
    """Costo de un episodio (mas bajo = mejor)."""
    c = 3.0 * min(met["incl_rms_deg"], 15.0)                  # inclinarse poco
    c += 15.0 * min(met["vel_err_rms"], 1.0)                  # seguir la velocidad pedida
    c += 3.0 * min(met.get("corriente_rueda_media", 0.0), 6.0)  # no vibrar ni gastar de mas
    c += 40.0 * max(0.0, met["fusible_calor_max"] - 0.6)      # lejos de quemar el fusible
    if not conduce:
        c += 5.0 * min(met["deriva_m"], 2.0)                  # quieto = no irse
    if not met["exito"]:
        t = met["t_caida"] or 0.0
        c += 100.0 + 100.0 * (1.0 - min(t / duracion, 1.0))  # caerse (antes = peor)
        causa = met["causa"] or ""
        if "FUSIBLE" in causa or "BMS" in causa:
            c += 20.0
    return float(c)


def a_dict(keys, x):
    return {k: float(np.exp(v)) for k, v in zip(keys, x)}


def escenarios_validacion(kind, duracion, n_aleatorios, rapido=False):
    nombres = ["nominal", "empujones", "bateria_baja", "juego_caja"] if rapido else list(E.ESCENARIOS)
    lista = [(n, E.ESCENARIOS[n]) for n in nombres]
    rng = np.random.default_rng(12345)
    for i in range(n_aleatorios):
        lista.append((f"aleatorio_{i + 1}", E.random_scenario(rng, 1.0, duracion, drive=(kind != "equipo"))))
    return lista


def validar(ev, kind, gains, lista, duracion):
    tareas = [(kind, gains, sc, 10_000 + i, duracion) for i, (_, sc) in enumerate(lista)]
    mets = ev.map(tareas)
    cs = [costo(m, duracion, maneja(sc, kind)) for m, (_, sc) in zip(mets, lista)]
    return float(np.mean(cs)), mets


# ======================================================================
def ganancias_iniciales(robot, kind, cfg):
    g = {}
    for k, *_ in parametros(kind, cfg):
        v = cfg.get(k)
        g[k] = float(v)
    return g


def escribir_header(path, kind, best, g0, val0, val1, n_val, robot, cfg):
    fecha = datetime.date.today().isoformat()
    guard = f"GANANCIAS_{kind.upper()}_H"
    L = [f"/* {os.path.basename(path)} - generado por entrenar.py ({fecha})",
         f" * Controlador: {NOMBRE[kind]}",
         f" * Validacion en {n_val} episodios con condiciones adversas (simulacion):",
         f" *   ganancias iniciales: {val0[1]}/{n_val} en pie, costo {val0[0]:.1f}",
         f" *   ganancias entrenadas: {val1[1]}/{n_val} en pie, costo {val1[0]:.1f}",
         " * OJO: solo probado en simulacion. Probar primero con el robot sostenido",
         " * (o colgado con las ruedas libres) y con la mano cerca del interruptor.",
         " */",
         f"#ifndef {guard}", f"#define {guard}", ""]
    if kind == "equipo":
        L.insert(2, " * Misma estructura que balance.c: solo hay que reemplazar estos numeros en")
        L.insert(3, " * firmware/wheel_hip_imu_fused/Core/Inc/balance.h")
    for k, _, _, macro, units in parametros(kind, cfg):
        L.append(f"#define {macro:<22s} {best[k]:10.4f}f   /* antes {g0[k]:.4f}f - {units} */")
    if config_mod.es_rs05(cfg):
        L += ["", "/* Ruedas con RobStride 05 (su firmware todavia no las maneja): mandar la velocidad",
              " * que da el PID de balance.c como velocidad MIT con kd = RS05_WHEEL_KD (kp = 0). */"]
    L += ["", f"#endif /* {guard} */", ""]
    with open(path, "w") as f:
        f.write("\n".join(L))


def graficar(path, hist, keys, g0, kind, c_ini=None):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    gens = [h["gen"] for h in hist]
    fig, ax = plt.subplots(1, 2, figsize=(14, 5))
    ax[0].plot(gens, [h["costo_min"] for h in hist], label="mejor candidato (episodios de esa generacion)")
    ax[0].plot(gens, [h["costo_mediana"] for h in hist], alpha=0.6, label="mediana de la generacion")
    vg = ([0] if c_ini is not None else []) + [h["gen"] for h in hist if h["costo_validacion"] is not None]
    vc = ([c_ini] if c_ini is not None else []) + [h["costo_validacion"] for h in hist if h["costo_validacion"] is not None]
    ax[0].plot(vg, vc, "ko-", label="validacion (mismos escenarios siempre)")
    ax[0].set_xlabel("generacion"); ax[0].set_ylabel("costo (mas bajo = mejor)")
    ax[0].set_yscale("log"); ax[0].legend(); ax[0].grid(alpha=0.3)
    ax[0].set_title(f"Entrenamiento: {NOMBRE[kind]}")
    for k in keys:
        ax[1].plot(gens, [h["media"][k] / g0[k] for h in hist], label=k)
    ax[1].set_yscale("log"); ax[1].set_xlabel("generacion"); ax[1].set_ylabel("ganancia / inicial")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3); ax[1].set_title("Ganancias (media de CMA-ES)")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


# ======================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--generaciones", type=int, default=40)
    ap.add_argument("--poblacion", type=int, default=12, help="candidatos por generacion")
    ap.add_argument("--episodios", type=int, default=8, help="episodios aleatorios por candidato y generacion")
    ap.add_argument("--duracion", type=float, default=10.0, help="segundos por episodio")
    ap.add_argument("--intensidad", type=float, default=1.0, help="0 = sin perturbaciones, 1 = todas")
    ap.add_argument("--sigma", type=float, default=0.35, help="paso inicial (en log: 0.35 = +-40 %%)")
    ap.add_argument("--procesos", type=int, default=None)
    ap.add_argument("--semilla", type=int, default=0)
    ap.add_argument("--validar_cada", type=int, default=5)
    ap.add_argument("--aleatorios_validacion", type=int, default=8)
    ap.add_argument("--continuar", default=None, help="JSON de un entrenamiento anterior")
    ap.add_argument("--rapido", action="store_true", help="prueba corta del proceso")
    ap.add_argument("--ideal", action="store_true", help="sensores perfectos")
    ap.add_argument("--perfil", default="real", choices=list(config_mod.PERFILES))
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args()
    if args.rapido:
        args.generaciones, args.poblacion, args.episodios = 4, 6, 3
        args.duracion, args.validar_cada, args.aleatorios_validacion = 6.0, 2, 1

    cfg = config_mod.apply_overrides(config_mod.aplicar_perfil(dict(config_mod.CONFIG), args.perfil), args.set)
    if args.ideal:
        cfg["sensores_realistas"] = False
    previo = None
    if args.continuar:
        with open(args.continuar) as f:
            previo = json.load(f)
        if previo.get("ctrl") != "equipo":
            sys.exit(f"{args.continuar} no es de su firmware (balance.c).")
    kind = "equipo"
    params = parametros(kind, cfg)
    keys = [p[0] for p in params]
    lo = np.log([p[1] for p in params])
    hi = np.log([p[2] for p in params])
    os.makedirs(OUT, exist_ok=True)

    from robot import Robot
    robot = Robot(dict(cfg), kind, xml_path=os.path.join(HERE, f".sdp27_principal_{os.getpid()}.xml"))
    try:
        os.remove(os.path.join(HERE, f".sdp27_principal_{os.getpid()}.xml"))
    except OSError:
        pass
    g0 = ganancias_iniciales(robot, kind, cfg)
    start = dict(g0)
    if previo:
        start.update({k: v for k, v in previo["ganancias"].items() if k in start})
    x0 = np.log([start[k] for k in keys])
    es = CMAES(x0, args.sigma, lam=args.poblacion, lo=lo, hi=hi, seed=args.semilla)
    rng = np.random.default_rng(args.semilla + 1)
    dur = args.duracion
    lista_val = escenarios_validacion(kind, dur, args.aleatorios_validacion, args.rapido)
    n_val = len(lista_val)

    ev = Evaluador(cfg, args.procesos)
    print(f"Entrenando: {NOMBRE[kind]}  ({len(keys)} ganancias, {args.generaciones} generaciones x "
          f"{es.lam} candidatos x {args.episodios} episodios de {dur:.0f} s, {ev.procesos} procesos)")
    print("Punto de partida:", ", ".join(f"{k}={v:.3g}" for k, v in start.items()))
    hist = []
    t_start = time.time()
    interrumpido = False
    with ev:
        t0 = time.time()
        c_ini, met_ini = validar(ev, kind, g0, lista_val, dur)
        ok_ini = sum(m["exito"] for m in met_ini)
        print(f"Validacion de las ganancias iniciales: {ok_ini}/{n_val} en pie, costo {c_ini:.1f} "
              f"({time.time() - t0:.0f} s)")
        best = dict(costo=c_ini, gains=dict(g0), gen=0, mets=met_ini)
        if previo:
            c_p, met_p = validar(ev, kind, start, lista_val, dur)
            if c_p < best["costo"]:
                best = dict(costo=c_p, gains=dict(start), gen=0, mets=met_p)
        try:
            for gen in range(1, args.generaciones + 1):
                tg = time.time()
                # curriculum: al principio condiciones mas suaves
                inten = args.intensidad * min(1.0, 0.4 + 0.6 * gen / max(1.0, 0.4 * args.generaciones))
                seeds = rng.integers(1, 2 ** 31 - 1, size=args.episodios)
                scen = [E.random_scenario(np.random.default_rng(int(s)), inten, dur, drive=(kind != "equipo"))
                        for s in seeds]
                X = es.ask()
                cands = [a_dict(keys, x) for x in X]
                tareas = [(kind, c, sc, int(s), dur) for c in cands for sc, s in zip(scen, seeds)]
                mets = ev.map(tareas)
                ne = args.episodios
                F = np.array([[costo(mets[i * ne + j], dur, maneja(scen[j], kind)) for j in range(ne)]
                              for i in range(len(cands))])
                f = F.mean(axis=1)
                es.tell(f)
                caidas = sum(not m["exito"] for m in mets)
                quemados = sum("FUSIBLE" in (m["causa"] or "") for m in mets)
                rec = dict(gen=gen, intensidad=inten, costo_min=float(f.min()), costo_mediana=float(np.median(f)),
                           caidas=caidas, fusibles=quemados, episodios=len(mets), sigma=es.sigma,
                           costo_validacion=None, media=a_dict(keys, es.m))
                cv_txt = ""
                if gen % args.validar_cada == 0 or gen == args.generaciones:
                    for nombre_c, gains in (("media", a_dict(keys, es.m)), ("mejor", cands[int(np.argmin(f))])):
                        cv, mv = validar(ev, kind, gains, lista_val, dur)
                        if nombre_c == "media":
                            rec["costo_validacion"] = cv
                            cv_txt = f"  | validacion {cv:6.1f} ({sum(m['exito'] for m in mv)}/{n_val} en pie)"
                        if cv < best["costo"]:
                            best = dict(costo=cv, gains=dict(gains), gen=gen, mets=mv)
                hist.append(rec)
                dt_g = time.time() - tg
                eta = (args.generaciones - gen) * (time.time() - t_start) / gen
                print(f"gen {gen:3d}/{args.generaciones}  costo mejor {f.min():6.1f}  mediana {np.median(f):6.1f}  "
                      f"caidas {caidas:3d}/{len(mets)}" + (f" (fusible {quemados})" if quemados else "") +
                      f"  sigma {es.sigma:.2f}  intensidad {inten:.2f}  {dt_g:4.0f} s{cv_txt}  (faltan ~{eta / 60:.0f} min)")
        except KeyboardInterrupt:
            interrumpido = True
            print("\nInterrumpido: guardo lo mejor encontrado hasta ahora (sin la tabla final).")

    gbest = best["gains"]
    ok_best = sum(m["exito"] for m in best["mets"])
    fecha = datetime.datetime.now().isoformat(timespec="seconds")
    data = dict(ctrl=kind, ganancias=gbest, iniciales=g0, fecha=fecha, generacion=best["gen"],
                validacion=dict(episodios=n_val, inicial=dict(costo=c_ini, en_pie=ok_ini),
                                entrenado=dict(costo=best["costo"], en_pie=ok_best)),
                opciones=dict(generaciones=args.generaciones, poblacion=es.lam, episodios=args.episodios,
                              duracion=dur, intensidad=args.intensidad, semilla=args.semilla, set=args.set,
                              sensores_realistas=cfg["sensores_realistas"], interrumpido=interrumpido))
    jpath = os.path.join(OUT, f"ganancias_{kind}.json")
    with open(jpath, "w") as f:
        json.dump(data, f, indent=2)
    hpath = os.path.join(OUT, f"ganancias_{kind}.h")
    escribir_header(hpath, kind, gbest, g0, (c_ini, ok_ini), (best["costo"], ok_best), n_val, robot, cfg)
    if hist:
        with open(os.path.join(OUT, f"entrenamiento_{kind}.csv"), "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["gen", "intensidad", "costo_min", "costo_mediana", "caidas", "fusibles", "episodios",
                         "sigma", "costo_validacion"] + keys)
            for h in hist:
                wr.writerow([h["gen"], f"{h['intensidad']:.3f}", f"{h['costo_min']:.3f}", f"{h['costo_mediana']:.3f}",
                             h["caidas"], h["fusibles"], h["episodios"], f"{h['sigma']:.4f}",
                             "" if h["costo_validacion"] is None else f"{h['costo_validacion']:.3f}"]
                            + [f"{h['media'][k]:.5g}" for k in keys])
        graficar(os.path.join(OUT, f"entrenamiento_{kind}.png"), hist, keys, g0, kind, c_ini)

    print(f"\nTiempo total: {(time.time() - t_start) / 60:.1f} min")
    print(f"\n{'ganancia':24s} {'inicial':>12s} {'entrenada':>12s}")
    for k in keys:
        print(f"{k:24s} {g0[k]:12.4g} {gbest[k]:12.4g}")
    if not interrumpido:
        print(f"\nValidacion ({n_val} episodios, siempre los mismos):")
        print(f"{'escenario':18s} {'inicial':>22s} {'entrenado':>22s}")
        for (nom, _), m0, m1 in zip(lista_val, met_ini, best["mets"]):
            fmt = lambda m: (f"en pie {m['incl_rms_deg']:5.2f} deg" if m["exito"] else
                             f"CAE {m['t_caida']:.1f} s" + (" fusible" if "FUSIBLE" in (m["causa"] or "") else ""))
            print(f"{nom:18s} {fmt(m0):>22s} {fmt(m1):>22s}")
    print(f"\nEn pie: {ok_ini}/{n_val} -> {ok_best}/{n_val}.   Costo: {c_ini:.1f} -> {best['costo']:.1f}")
    print(f"Guardado: {os.path.relpath(jpath, HERE)}, {os.path.relpath(hpath, HERE)}"
          + (f", resultados/entrenamiento_{kind}.png" if hist else ""))
    print(f"Verlo:     mjpython sim.py --ganancias {os.path.relpath(jpath, HERE)} --tour")
    print(f"Evaluarlo: python evaluar.py --ganancias {os.path.relpath(jpath, HERE)}")


if __name__ == "__main__":
    main()
