"""
evaluar.py - Prueba su firmware (balance.c) en todas las condiciones adversas y arma una tabla.

  python evaluar.py                                    # balance.c tal cual, en los 18 escenarios
  python evaluar.py --ganancias resultados/ganancias_equipo.json    # con numeros entrenados
  python evaluar.py --escenarios viento,alfombra,bateria_baja --repeticiones 3
  python evaluar.py --set fusible_A=0                  # sin fusible, para ver si es el limite
  python evaluar.py --ideal                            # sensores perfectos

Guarda resultados/evaluacion_<perfil>.csv y .md (real, propuesta o v2)
Nota: su firmware no maneja (no tiene comandos de velocidad): en todos los escenarios se
evalua quedandose quieto.
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

import config as config_mod
import environment as E
from episodios import Evaluador

HERE = os.path.dirname(os.path.abspath(__file__))
RS05 = False
NOMBRE = {"equipo": "equipo (balance.c)"}


def cargar_ganancias(path):
    with open(path) as f:
        data = json.load(f)
    return data.get("ctrl"), dict(data["ganancias"])


def celda(r):
    if r["exitos"] == r["n"]:
        return f"en pie  {r['incl_rms_deg']:4.1f} deg"
    if r["exitos"] == 0:
        return f"CAE {r['t_caida']:4.1f} s{' (' + r['causa'] + ')' if r['causa'] else ''}"
    return f"{r['exitos']}/{r['n']} en pie"


def resumir(mets):
    n = len(mets)
    ok = [m for m in mets if m["exito"]]
    caidas = [m for m in mets if not m["exito"]]
    causa = ""
    if caidas:
        c = caidas[0]["causa"] or ""
        causa = "fusible" if "FUSIBLE" in c else ("BMS" if "BMS" in c else ("error" if c.startswith("error") else ""))
    avg = lambda k: float(np.mean([m[k] for m in mets]))
    return dict(n=n, exitos=len(ok), t_caida=float(np.mean([m["t_caida"] for m in caidas])) if caidas else None,
                causa=causa, incl_rms_deg=avg("incl_rms_deg"), incl_max_deg=avg("incl_max_deg"),
                vel_err_rms=avg("vel_err_rms"), deriva_m=avg("deriva_m"), bateria_A_media=avg("bateria_A_media"),
                bateria_A_max=max(m["bateria_A_max"] for m in mets),
                fusible_calor_max=max(m["fusible_calor_max"] for m in mets), energia_Wh=avg("energia_Wh"),
                corriente_rueda_max=max(m["corriente_rueda_max"] for m in mets))


def evaluar(cfg, kinds, nombres, repeticiones=1, duracion=10.0, procesos=None, ganancias=None, semilla=0):
    """Devuelve {kind: {escenario: resumen}}. ganancias = {kind: dict} (opcional)."""
    ganancias = ganancias or {}
    tareas, claves = [], []
    for kind in kinds:
        for i, nom in enumerate(nombres):
            for rep in range(repeticiones):
                tareas.append((kind, ganancias.get(kind), E.ESCENARIOS[nom], semilla + 1000 * rep + i, duracion))
                claves.append((kind, nom))
    with Evaluador(cfg, procesos) as ev:
        mets = ev.map(tareas)
    out = {k: {} for k in kinds}
    for (kind, nom) in dict.fromkeys(claves):
        out[kind][nom] = resumir([m for (k2, n2), m in zip(claves, mets) if (k2, n2) == (kind, nom)])
    return out


def tabla_detallada(res, kind):
    hdr = ["Escenario", "En pie", "Cae a (s)", "Incl. rms (deg)", "Incl. max (deg)", "Error vel. (m/s)",
           "Bateria media/max (A)", "Fusible max", "Corriente rueda max (A)", "Energia (Wh)"]
    rows = []
    for nom, r in res[kind].items():
        rows.append([nom, f"{r['exitos']}/{r['n']}",
                     "-" if r["t_caida"] is None else f"{r['t_caida']:.1f}" + (f" ({r['causa']})" if r["causa"] else ""),
                     f"{r['incl_rms_deg']:.2f}", f"{r['incl_max_deg']:.1f}", f"{r['vel_err_rms']:.3f}",
                     f"{r['bateria_A_media']:.2f} / {r['bateria_A_max']:.2f}", f"{100 * r['fusible_calor_max']:.0f} %",
                     f"{r['corriente_rueda_max']:.2f}" + ("" if RS05 else (" (>3 A: fuera de la hoja del L298N)"
                                                           if r["corriente_rueda_max"] > 3.0 else
                                                           " (>2 A DC del L298N)" if r["corriente_rueda_max"] > 2.0 else "")),
                     f"{r['energia_Wh']:.3f}"])
    return hdr, rows


def imprimir(hdr, rows):
    w = [max(len(str(x)) for x in col) for col in zip(hdr, *rows)]
    line = "  ".join(h.ljust(n) for h, n in zip(hdr, w))
    print(line)
    print("-" * len(line))
    for r in rows:
        print("  ".join(str(x).ljust(n) for x, n in zip(r, w)))


def guardar(hdr, rows, tag, titulo):
    d = os.path.join(HERE, "resultados")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, f"evaluacion_{tag}.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(hdr)
        wr.writerows(rows)
    with open(os.path.join(d, f"evaluacion_{tag}.md"), "w") as f:
        f.write(f"# {titulo}\n\n| " + " | ".join(hdr) + " |\n|" + "---|" * len(hdr) + "\n")
        for r in rows:
            f.write("| " + " | ".join(str(x) for x in r) + " |\n")
    print(f"\nGuardado en resultados/evaluacion_{tag}.csv y .md")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ganancias", default=None, help="JSON de entrenar.py")
    ap.add_argument("--escenarios", default=None, help="lista separada por comas (por defecto todos)")
    ap.add_argument("--repeticiones", type=int, default=1, help="semillas distintas por escenario")
    ap.add_argument("--duracion", type=float, default=10.0)
    ap.add_argument("--procesos", type=int, default=None)
    ap.add_argument("--ideal", action="store_true", help="sensores perfectos")
    ap.add_argument("--perfil", default="real", choices=list(config_mod.PERFILES),
                    help="real (el robot de hoy), propuesta o v2 (prototipo 2)")
    ap.add_argument("--set", action="append", default=[])
    args = ap.parse_args()

    cfg = config_mod.apply_overrides(config_mod.aplicar_perfil(dict(config_mod.CONFIG), args.perfil), args.set)
    print(f"Perfil: {args.perfil} = {config_mod.PERFILES_DESC[args.perfil]}")
    global RS05
    RS05 = config_mod.es_rs05(cfg)
    if RS05:
        print("Ruedas: RobStride 05 (version futura).")
    if args.ideal:
        cfg["sensores_realistas"] = False
    ganancias = {}
    kind = "equipo"
    if args.ganancias:
        g_kind, g = cargar_ganancias(args.ganancias)
        if g_kind != kind:
            sys.exit(f"{args.ganancias} no es de su firmware (balance.c).")
        ganancias[kind] = g
    kinds = [kind]
    nombres = args.escenarios.split(",") if args.escenarios else list(E.ESCENARIOS)
    for n in nombres:
        if n not in E.ESCENARIOS:
            sys.exit(f"Escenario desconocido: {n}. Opciones: {', '.join(E.ESCENARIOS)}")

    ev = Evaluador(cfg, args.procesos)
    print(f"Evaluando {', '.join(NOMBRE[k] for k in kinds)} en {len(nombres)} escenarios x {args.repeticiones} "
          f"({args.duracion:.0f} s cada uno) con {ev.procesos} procesos...")
    t0 = time.time()
    res = evaluar(cfg, kinds, nombres, args.repeticiones, args.duracion, args.procesos, ganancias)
    print(f"listo en {time.time() - t0:.0f} s\n")

    sufijo = "_entrenado" if ganancias else ""
    if True:
        hdr, rows = tabla_detallada(res, kind)
        tot = sum(r["exitos"] for r in res[kind].values()), sum(r["n"] for r in res[kind].values())
        print(f"Controlador: {NOMBRE[kind]}{' (ganancias de ' + args.ganancias + ')' if ganancias else ''}")
        imprimir(hdr, rows)
        print(f"\nEn pie en {tot[0]} de {tot[1]} episodios.")
        guardar(hdr, rows, args.perfil + sufijo, f"Evaluacion ({args.perfil}): {NOMBRE[kind]}")
    print("Nota: su firmware no maneja: se queda quieto en todos los escenarios.")


if __name__ == "__main__":
    main()
