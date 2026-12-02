#!/bin/bash
# Dört koşu/labirent: normal ve loş, varsayılan ve farklı başlangıç yönü.
set -u
cd "$(dirname "$0")/.."
mkdir -p docs/olcum

run_one() {
  local label=$3
  bash tools/run_mission.sh "$@"
  cp "$HOME"/eval_results/eval_${label}.* docs/olcum/ 2>/dev/null || true
  cp "$HOME"/eval_results/eval_${label}_err.png docs/olcum/ 2>/dev/null || true
  if [[ ! -f docs/olcum/eval_${label}.md ]]; then
    cp "/tmp/mission_${label}.log" "docs/olcum/${label}_launch.log"
  fi
}

# İlk a_normal koşusu ayrı başlatılır; burada kalan yedi koşu yer alır.
run_one a normal a_normal_yaw0 800 0.900 0.900 0.0
run_one a dim a_dim 800 '' '' '' 60
run_one a dim a_dim_yaw0 800 0.900 0.900 0.0
run_one b normal b_normal 800
run_one b normal b_normal_yaw0 800 0.900 0.900 0.0
run_one b dim b_dim 800
run_one b dim b_dim_yaw0 800 0.900 0.900 0.0
