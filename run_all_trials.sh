#!/bin/bash
# Corre la pasada de reconocimiento (Gazebo + recon_pass) en TODOS los ensayos
# de un directorio y, al final, estima / evalua / reporta.
#
# Uso:
#   ./run_all_trials.sh                       # ~/vla_runs/test, estimador owlv2
#   RUN=~/vla_runs/test ESTIMATORS="owlv2 owlv2_rgbd" ./run_all_trials.sh
#   ONLY="S1_seed0000 S3_seed0019" ./run_all_trials.sh   # solo esos ensayos
#   FORCE=1 ./run_all_trials.sh               # rehace tambien los que ya tienen views.yaml
#   SKIP_EVAL=1 ./run_all_trials.sh           # solo capturas, sin estimar
#
# Requisito: haber corrido antes `generate-scenes --out $RUN --split test`.
# Logs por ensayo: $RUN/<ensayo>/launch.log y recon.log
# Resumen del lote: $RUN/batch_summary.txt

ENV_SH="${ENV_SH:-$HOME/ROS2Dev/VLA_Model/env.sh}"
WS="${WS:-$HOME/ROS2Dev/VLA_Model}"
RUN="${RUN:-$HOME/vla_runs/test}"
ESTIMATORS="${ESTIMATORS:-owlv2}"
READY_TOPIC="${READY_TOPIC:-/camera/image}"   # tema que indica que Gazebo ya esta arriba
READY_TIMEOUT="${READY_TIMEOUT:-120}"          # s maximos esperando a Gazebo
RECON_TIMEOUT="${RECON_TIMEOUT:-900}"          # s maximos para la pasada de un ensayo
EXTRA_WAIT="${EXTRA_WAIT:-8}"                  # s extra tras ver el tema (controladores)

source "$ENV_SH" || { echo "No pude cargar $ENV_SH"; exit 1; }
[ -d "$RUN" ] || { echo "No existe $RUN. Corre generate-scenes primero."; exit 1; }

LPID=""
cleanup_sim() {
  if [ -n "$LPID" ]; then
    kill -INT -"$LPID" 2>/dev/null
    sleep 5
    kill -TERM -"$LPID" 2>/dev/null
  fi
  pkill -f "gz sim" 2>/dev/null
  sleep 3
  LPID=""
}
trap 'echo; echo "Interrumpido: cierro Gazebo"; cleanup_sim; exit 130' INT TERM

wait_ready() {
  local t=0
  while [ "$t" -lt "$READY_TIMEOUT" ]; do
    if timeout 10 ros2 topic list 2>/dev/null | grep -qx "$READY_TOPIC"; then
      sleep "$EXTRA_WAIT"; return 0
    fi
    sleep 3; t=$((t + 3))
  done
  return 1
}

if [ -n "$ONLY" ]; then
  trials=(); for n in $ONLY; do trials+=("$RUN/$n"); done
else
  trials=("$RUN"/S*_seed*)
fi

: > "$RUN/batch_summary.txt"
ok=0; fail=0; skipped=0
total=${#trials[@]}; i=0

for trial in "${trials[@]}"; do
  i=$((i + 1)); name=$(basename "$trial")
  if [ ! -d "$trial" ]; then
    echo "[$i/$total] $name: no existe"; echo "NO_EXISTE $name" >> "$RUN/batch_summary.txt"; fail=$((fail + 1)); continue
  fi
  if [ -f "$trial/views.yaml" ] && [ -z "$FORCE" ]; then
    echo "[$i/$total] $name: ya tiene views.yaml (salto; FORCE=1 para rehacer)"
    echo "SALTADO $name" >> "$RUN/batch_summary.txt"; skipped=$((skipped + 1)); continue
  fi

  echo "[$i/$total] === $name ==="
  setsid ros2 launch vla_pose_eval vla_pose_eval.launch.py trial_dir:="$trial" \
      > "$trial/launch.log" 2>&1 &
  LPID=$!

  if ! wait_ready; then
    echo "    Gazebo no levanto en ${READY_TIMEOUT}s (ver $trial/launch.log)"
    echo "FALLO_LAUNCH $name" >> "$RUN/batch_summary.txt"; fail=$((fail + 1)); cleanup_sim; continue
  fi

  timeout "$RECON_TIMEOUT" ros2 run vla_pose_eval recon_pass \
      --ros-args -p trial_dir:="$trial" > "$trial/recon.log" 2>&1
  rc=$?
  if [ "$rc" -eq 0 ] && [ -f "$trial/views.yaml" ]; then
    echo "    OK"; echo "OK $name" >> "$RUN/batch_summary.txt"; ok=$((ok + 1))
  else
    echo "    FALLO (codigo $rc; ver $trial/recon.log)"
    echo "FALLO_RECON($rc) $name" >> "$RUN/batch_summary.txt"; fail=$((fail + 1))
  fi
  cleanup_sim
done

echo
echo "Capturas: $ok OK, $fail con fallo, $skipped saltados (de $total)."
echo "Detalle: $RUN/batch_summary.txt"

if [ -z "$SKIP_EVAL" ]; then
  echo
  echo "=== Estimar, evaluar y reportar: $ESTIMATORS ==="
  python3 "$WS/src/vla_pose_eval/vla_pose_eval/scripts/run_vla_eval.py" \
      --run-dir "$RUN" --estimators $ESTIMATORS
fi
