#!/bin/bash
# Final source revision: 2 mazes x normal/dim x two initial orientations.
set -u
cd "$(dirname "$0")/.."
mkdir -p docs/olcum

run_one() {
  local label=$3
  echo "=== $label ==="
  bash tools/run_mission.sh "$@"
  cp "$HOME"/eval_results/eval_${label}.* docs/olcum/ 2>/dev/null || true
  cp "$HOME"/eval_results/eval_${label}_err.png docs/olcum/ 2>/dev/null || true
  if ps -ef | grep -q '[m]ission_evaluator'; then
    echo "UYARI: $label sonrasinda evaluator sureci kaldi"
    pkill -9 -f '[m]ission_evaluator' || true
  fi
}

run_one a normal a_normal_delivery 800
run_one a normal a_normal_delivery_yaw0 800 0.900 0.900 0.0
run_one a dim a_dim_delivery 800
run_one a dim a_dim_delivery_yaw0 800 0.900 0.900 0.0
run_one b normal b_normal_delivery 800
run_one b normal b_normal_delivery_yaw0 800 0.900 0.900 0.0
run_one b dim b_dim_delivery 800
run_one b dim b_dim_delivery_yaw0 800 0.900 0.900 0.0
