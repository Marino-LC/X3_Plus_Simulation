#!/usr/bin/env python3
"""Análisis de resultados del AG (sirve para Gazebo y MuJoCo; no necesita ROS).

  # varias semillas: una fila por corrida + media ± desviación por simulador/modo
  python3 analizar_resultados.py semillas gz/seed_*/ag_results.json mj/seed_*/ag_results.json --out resumen

  # lista fija de configuraciones (ag_configs.json) de uno o más simuladores
  python3 analizar_resultados.py configs gz/ag_configs.json mj/ag_configs.json --out resumen_cfg

  # Kendall tau-b entre dos simuladores sobre las mismas configuraciones
  python3 analizar_resultados.py kendall gz/ag_configs.json mj/ag_configs.json

Acepta carpetas (busca ag_results.json / ag_configs.json dentro, también en
seed_*/). Con --out escribe <out>.md, <out>.csv y <out>.json.
"""
import argparse
import csv
import glob
import itertools
import json
import math
import os
import sys


def _files(paths, name):
    out = []
    for p in paths:
        if os.path.isdir(p):
            out += sorted(glob.glob(os.path.join(p, name)) +
                          glob.glob(os.path.join(p, "seed_*", name)))
        else:
            out.append(p)
    return out


def _get(d, *keys, default=None):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    return d


def _stats(v):
    v = [x for x in v if isinstance(x, (int, float)) and math.isfinite(x)]
    if not v:
        return None, None, 0
    m = sum(v) / len(v)
    sd = math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else 0.0
    return m, sd, len(v)


def _fmt(x, nd=3):
    if x is None:
        return "—"
    if isinstance(x, float):
        return f"{x:.{nd}f}"
    return str(x)


def _write(out, rows, cols, md_text):
    if not out:
        return
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out + ".md", "w") as f:
        f.write(md_text)
    with open(out + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    with open(out + ".json", "w") as f:
        json.dump(rows, f, indent=2)
    print(f"\nEscrito: {out}.md, {out}.csv, {out}.json")


def _md_table(rows, cols):
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        lines.append("| " + " | ".join(_fmt(r.get(c)) for c in cols) + " |")
    return "\n".join(lines) + "\n"


# ── semillas ──────────────────────────────────────────────────────────────────
SEED_COLS = ["simulador", "modo", "semilla", "kp", "ki", "kd", "fitness",
             "generaciones", "rondas", "eval_validas", "eval_repetidas_rtf",
             "eval_descartadas_rtf", "t_sim_s", "t_pared_s", "rtf_global",
             "cpu_ag_s", "cpu_sistema_pct", "P1_vx_gt", "P1_vx_odom",
             "P4_vy_gt", "P4_vy_odom", "archivo"]


def _seed_row(path):
    d = json.load(open(path))
    best, rec = d.get("best", {}), d.get("recursos", {})
    ev = rec.get("evaluaciones", {})
    return {
        "simulador": _get(d, "entorno", "simulador", default="?"),
        "modo": _get(d, "entorno", "modo", default="?"),
        "semilla": _get(d, "entorno", "semilla", default=_get(d, "config", "seed")),
        "kp": best.get("kp"), "ki": best.get("ki"), "kd": best.get("kd"),
        "fitness": best.get("fitness"),
        "generaciones": len(d.get("generations", [])),
        "rondas": len(d.get("rounds", [])),
        "eval_validas": ev.get("validas"),
        "eval_repetidas_rtf": ev.get("repetidas_por_rtf"),
        "eval_descartadas_rtf": ev.get("descartadas_por_rtf",
                                       len(d.get("discarded_rtf", [])) or None),
        "t_sim_s": rec.get("tiempo_simulacion_s"),
        "t_pared_s": rec.get("tiempo_pared_s"),
        "rtf_global": rec.get("rtf_global"),
        "cpu_ag_s": rec.get("cpu_proceso_ag_s"),
        "cpu_sistema_pct": rec.get("cpu_sistema_pct_medio"),
        "P1_vx_gt": _get(best, "slip", "P1", "vx", "gt"),
        "P1_vx_odom": _get(best, "slip", "P1", "vx", "odom"),
        "P4_vy_gt": _get(best, "slip", "P4", "vy", "gt"),
        "P4_vy_odom": _get(best, "slip", "P4", "vy", "odom"),
        "archivo": path,
    }


def cmd_semillas(a):
    files = _files(a.paths, "ag_results.json")
    if not files:
        sys.exit("No se encontró ningún ag_results.json")
    rows = [_seed_row(f) for f in files]
    md = "## Corridas\n\n" + _md_table(rows, SEED_COLS[:-1])
    groups = {}
    for r in rows:
        groups.setdefault((r["simulador"], r["modo"]), []).append(r)
    summ = []
    num = ["kp", "ki", "kd", "fitness", "generaciones", "eval_validas",
           "eval_repetidas_rtf", "eval_descartadas_rtf", "t_sim_s", "t_pared_s",
           "rtf_global", "cpu_ag_s", "cpu_sistema_pct", "P1_vx_gt", "P4_vy_gt",
           "P4_vy_odom"]
    md += "\n## Media ± desviación estándar por simulador\n\n"
    for (sim, modo), rs in groups.items():
        line = {"simulador": sim, "modo": modo, "n_semillas": len(rs)}
        for k in num:
            m, sd, n = _stats([r[k] for r in rs])
            line[k] = m
            line[k + "_sd"] = sd
        summ.append(line)
        md += f"**{sim} ({modo}), {len(rs)} semilla(s)**\n\n"
        md += "| variable | media | desv. est. | n |\n|---|---|---|---|\n"
        for k in num:
            m, sd, n = _stats([r[k] for r in rs])
            md += f"| {k} | {_fmt(m)} | {_fmt(sd)} | {n} |\n"
        if len(rs) < 5:
            md += f"\n> Solo {len(rs)} semilla(s): el protocolo pide al menos 5.\n"
        md += "\n"
    print(md)
    _write(a.out, rows + summ, SEED_COLS + ["n_semillas"] +
           [k + "_sd" for k in num], md)


# ── configuraciones ───────────────────────────────────────────────────────────
def _configs(path):
    d = json.load(open(path))
    sim = f"{_get(d, 'entorno', 'simulador', default='?')} ({_get(d, 'entorno', 'modo', default='?')})"
    return sim, {r["config"]: r for r in d.get("resumen", [])}, d


def cmd_configs(a):
    files = _files(a.paths, "ag_configs.json")
    rows = []
    for f in files:
        sim, res, d = _configs(f)
        for name, r in res.items():
            rows.append({"simulador": sim, "config": name, "kp": r["kp"], "ki": r["ki"],
                         "kd": r["kd"], "fitness_media": r["fitness_media"],
                         "fitness_desv": r["fitness_desv"], "n": r["n"], "archivo": f})
    md = _md_table(rows, ["simulador", "config", "kp", "ki", "kd",
                          "fitness_media", "fitness_desv", "n"])
    print(md)
    _write(a.out, rows, ["simulador", "config", "kp", "ki", "kd", "fitness_media",
                         "fitness_desv", "n", "archivo"], md)


def _kendall_tau_b(x, y):
    nc = nd = tx = ty = 0
    for i, j in itertools.combinations(range(len(x)), 2):
        dx, dy = x[i] - x[j], y[i] - y[j]
        if dx == 0 and dy == 0:
            continue
        if dx == 0:
            tx += 1
        elif dy == 0:
            ty += 1
        elif dx * dy > 0:
            nc += 1
        else:
            nd += 1
    den = math.sqrt((nc + nd + tx) * (nc + nd + ty))
    return (nc - nd) / den if den else float("nan")


def cmd_kendall(a):
    (sa, ra, _), (sb, rb, _) = _configs(a.a), _configs(a.b)
    common = [c for c in ra if c in rb]
    n = len(common)
    if n < 3:
        sys.exit(f"Solo {n} configuraciones en común: hacen falta al menos 3.")
    x = [ra[c]["fitness_media"] for c in common]
    y = [rb[c]["fitness_media"] for c in common]
    tau = _kendall_tau_b(x, y)
    # p exacta por permutaciones (n <= 9) o aproximación normal
    if n <= 9:
        taus = [_kendall_tau_b(x, list(p)) for p in itertools.permutations(y)]
        p = sum(1 for t in taus if abs(t) >= abs(tau) - 1e-12) / len(taus)
        metodo = "exacta (permutaciones)"
    else:
        z = 3 * tau * math.sqrt(n * (n - 1)) / math.sqrt(2 * (2 * n + 5))
        p = math.erfc(abs(z) / math.sqrt(2))
        metodo = "aproximación normal"
    pairs = n * (n - 1) // 2
    print(f"Configuraciones en común: {n} ({pairs} pares)")
    print(f"Kendall tau-b ({sa} vs {sb}) = {tau:.3f}   p = {p:.4f} [{metodo}]")
    print(f"Resolución: tau cambia en pasos de 2/{pairs} = {2 / pairs:.3f}.")
    if n == 3:
        print("Con 3 configuraciones tau solo puede valer ±1/3 o ±1, y ni τ = 1 "
              "es significativo (p = 0.33). Usen al menos 8 configuraciones.")
    elif p > 0.05:
        print("p > 0.05: con estas configuraciones no se puede afirmar que los "
              "rankings coincidan.")
    print("\n| config | " + sa + " | " + sb + " |\n|---|---|---|")
    for c, xa, yb in zip(common, x, y):
        print(f"| {c} | {xa:.3f} | {yb:.3f} |")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("semillas", help="resumen de varias corridas del AG")
    s.add_argument("paths", nargs="+")
    s.add_argument("--out")
    s.set_defaults(fn=cmd_semillas)
    c = sub.add_parser("configs", help="tabla de ag_configs.json")
    c.add_argument("paths", nargs="+")
    c.add_argument("--out")
    c.set_defaults(fn=cmd_configs)
    k = sub.add_parser("kendall", help="Kendall tau-b entre dos ag_configs.json")
    k.add_argument("a")
    k.add_argument("b")
    k.set_defaults(fn=cmd_kendall)
    args = ap.parse_args()
    args.fn(args)
