#!/usr/bin/env python3
"""AG de sintonización PID (ag_motion_tests.py, sin modificar) sobre MuJoCo, sin ROS.

Usa los archivos reales de omni_dofbot_bringup/src (AG, nodo cinemático con PID
+ planta del motor, odometría) y el puente de MuJoCo, conectados en proceso y
en paso fijo (ver omni_dofbot_mujoco/lockstep.py). Corre más rápido que tiempo
real y es determinista con --seed.

Ejemplos:
  # una batería P1-P4 con unas ganancias (una evaluación del AG)
  python3 run_ag_mujoco.py --battery 0.8 0.06 0.5

  # AG de humo (población 8, 3 generaciones, 1 ronda)
  python3 run_ag_mujoco.py --smoke --seed 1 --out resultados_humo

  # AG completo con la configuración de ag_motion_tests.py
  python3 run_ag_mujoco.py --seed 1 --out resultados_ag

  # protocolo: 5 semillas, 4 en paralelo; resumen en resultados_ag/resumen_semillas.md
  python3 run_ag_mujoco.py --seeds 1 2 3 4 5 --jobs 4 --out resultados_ag

  # lista fija de configuraciones, 5 repeticiones (para Kendall entre simuladores)
  python3 run_ag_mujoco.py --configs configs_kendall.csv --reps 5 --seed 1 --out configs_mujoco

  # verlo en el visor a velocidad real (requiere pantalla)
  python3 run_ag_mujoco.py --battery 0.8 0.06 0.5 --viewer --realtime

Salidas del AG (en --out): ag_results.json, ag_results.png, ag_results.html,
igual que en Gazebo, más ag_log.txt con todo el registro. Con --configs:
ag_configs.json. Con --seeds: una carpeta seed_N por semilla y el resumen.
"""
import argparse
import json
import os
import subprocess
import sys
import time

import _path  # noqa: F401

HERE = os.path.dirname(os.path.abspath(__file__))


def _run_seeds(a, passthrough):
    """Lanza una corrida por semilla (procesos separados, hasta --jobs a la vez)."""
    os.makedirs(a.out, exist_ok=True)
    pending = list(a.seeds)
    running = {}
    t0 = time.perf_counter()
    while pending or running:
        while pending and len(running) < a.jobs:
            s = pending.pop(0)
            out = os.path.join(a.out, f"seed_{s}")
            os.makedirs(out, exist_ok=True)
            cmd = [sys.executable, os.path.abspath(__file__), *passthrough,
                   "--seed", str(s), "--out", out]
            term = open(os.path.join(out, "terminal.txt"), "w")
            running[s] = (subprocess.Popen(cmd, stdout=term, stderr=subprocess.STDOUT), term)
            print(f"[semillas] semilla {s} iniciada -> {out}", flush=True)
        time.sleep(2)
        for s, (p, term) in list(running.items()):
            if p.poll() is not None:
                term.close()
                del running[s]
                estado = "terminó" if p.returncode == 0 else f"FALLÓ (código {p.returncode})"
                print(f"[semillas] semilla {s} {estado} "
                      f"({time.perf_counter() - t0:.0f} s desde el inicio)", flush=True)
    dirs = [os.path.join(a.out, f"seed_{s}") for s in a.seeds]
    name = "ag_configs.json" if a.configs else "ag_results.json"
    sub = "configs" if a.configs else "semillas"
    files = [os.path.join(d, name) for d in dirs if os.path.isfile(os.path.join(d, name))]
    if files:
        subprocess.run([sys.executable, os.path.join(HERE, "analizar_resultados.py"),
                        sub, *files, "--out", os.path.join(a.out, f"resumen_{sub}")])
    else:
        print("[semillas] ninguna corrida dejó resultados")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--battery", nargs=3, type=float, metavar=("KP", "KI", "KD"),
                    help="solo una batería P1-P4 con estas ganancias")
    ap.add_argument("--smoke", action="store_true",
                    help="AG de humo: POP_SIZE=8, N_GEN=3, MAX_ROUNDS=1")
    ap.add_argument("--pop", type=int, help="sobrescribe POP_SIZE")
    ap.add_argument("--gen", type=int, help="sobrescribe N_GEN")
    ap.add_argument("--max-rounds", type=int, help="sobrescribe MAX_ROUNDS")
    ap.add_argument("--seed", type=int, help="semilla de random (corrida reproducible)")
    ap.add_argument("--seeds", type=int, nargs="+",
                    help="varias semillas: una corrida (y carpeta seed_N) por semilla")
    ap.add_argument("--jobs", type=int, default=1,
                    help="con --seeds: corridas en paralelo (cada una usa 1 núcleo)")
    ap.add_argument("--configs", help="CSV kp,ki,kd[,nombre]: evalúa esas configuraciones "
                                      "en vez de correr el AG (CONFIGS_CSV)")
    ap.add_argument("--reps", type=int, default=1,
                    help="con --configs: repeticiones por configuración")
    ap.add_argument("--w-vel", type=float,
                    help="sobrescribe W_VEL del AG: peso del seguimiento de velocidad "
                         "(0 = costo original; ver CHANGELOG #10)")
    ap.add_argument("--out", default="resultados_ag_mujoco", help="carpeta de salida")
    ap.add_argument("--model", help="MJCF (por defecto models/omni_dofbot_arena.xml)")
    ap.add_argument("--bringup-dir", help="carpeta con ag_motion_tests.py y los nodos")
    ap.add_argument("--viewer", action="store_true", help="abrir el visor de MuJoCo")
    ap.add_argument("--realtime", action="store_true", help="con --viewer: a velocidad real")
    ap.add_argument("--verbose", action="store_true",
                    help="mostrar también el INFO de los nodos cinemático y de odometría")
    a = ap.parse_args()

    if a.seeds:
        passthrough = []
        for flag in ("pop", "gen", "max_rounds", "w_vel", "model", "bringup_dir", "reps"):
            v = getattr(a, flag)
            if v is not None and not (flag == "reps" and not a.configs):
                passthrough += [f"--{flag.replace('_', '-')}", str(v)]
        if a.configs:
            passthrough += ["--configs", os.path.abspath(a.configs)]
        for flag in ("smoke", "verbose"):
            if getattr(a, flag):
                passthrough.append(f"--{flag}")
        _run_seeds(a, passthrough)
        sys.exit(0)

    from omni_dofbot_mujoco.lockstep import LockstepWorld
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "ag_log.txt"), "w") as log:
        w = LockstepWorld(model_path=a.model, bringup_dir=a.bringup_dir,
                          verbose=a.verbose, viewer=a.viewer, realtime=a.realtime,
                          log_file=log)
        w.configure(W_VEL=a.w_vel)
        t0 = time.perf_counter()
        try:
            if a.battery:
                r = w.evaluate(*a.battery)
                wall = time.perf_counter() - t0
                r["wall_s"] = wall
                print(json.dumps(r, indent=2))
                with open(os.path.join(a.out, "bateria.json"), "w") as f:
                    json.dump(r, f, indent=2)
            else:
                if a.smoke:
                    w.configure(POP_SIZE=8, N_GEN=3, MAX_ROUNDS=1)
                w.configure(POP_SIZE=a.pop, N_GEN=a.gen, MAX_ROUNDS=a.max_rounds)
                if a.configs:
                    w.configure(CONFIGS_CSV=os.path.abspath(a.configs), CONFIG_REPS=a.reps)
                w.run_ag(out_dir=a.out, seed=a.seed)
                wall = time.perf_counter() - t0
            print(f"Tiempo de simulación {w.sim.time:.1f} s en {wall:.1f} s de pared "
                  f"({w.sim.time / wall:.1f}x). Salidas en {os.path.abspath(a.out)}")
        finally:
            w.close()
