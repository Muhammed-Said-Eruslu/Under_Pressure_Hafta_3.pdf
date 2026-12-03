#!/bin/bash
# Tam gorev kosusu: hedefe ulasip /mission/complete verene kadar (veya sure dolana).
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
MAZE=${1:-a}
LIGHT=${2:-normal}
LABEL=${3:-${MAZE}_${LIGHT}}
MAXW=${4:-320}
START_X=${5:-}
START_Y=${6:-}
START_YAW=${7:-}
DROPOUT_START=${8:-}
LOG=/tmp/mission_${LABEL}.log
rm -f ~/eval_results/eval_${LABEL}.* ~/eval_results/eval_${LABEL}_err.png
START_ARGS=()
if [[ -n "$START_X" ]]; then START_ARGS+=("x:=$START_X"); fi
if [[ -n "$START_Y" ]]; then START_ARGS+=("y:=$START_Y"); fi
if [[ -n "$START_YAW" ]]; then START_ARGS+=("yaw:=$START_YAW"); fi
if [[ -n "$DROPOUT_START" ]]; then START_ARGS+=("dropout_start:=$DROPOUT_START"); fi
ros2 launch up_week3 week3.launch.py maze:=$MAZE lighting:=$LIGHT \
    evaluator:=true label:=$LABEL gui:=false \
    "${START_ARGS[@]}" > "$LOG" 2>&1 &
LP=$!
echo "KOSU basladi: maze=$MAZE lighting=$LIGHT label=$LABEL (max ${MAXW}s)"
DONE=0
for i in $(seq 1 $((MAXW/10))); do
  sleep 10
  if grep -q "DEGERLENDIRME" "$LOG" 2>/dev/null; then
    DONE=1; break
  fi
done
for i in $(seq 1 30); do
  [[ -f ~/eval_results/eval_${LABEL}_err.png ]] && break
  sleep 1
done
echo "=== gorev/degerlendirme loglari ==="
grep -E "GOREV TAMAM|DEGERLENDIRME|basari=|sure=|RMSE|son konum|Hedef tolerans|CARPISMA|APPROACH" "$LOG" | tail -20
echo "=== son explorer durumu ==="
grep -E "\[EXPLORE\]|\[APPROACH\]" "$LOG" | tail -3
kill $LP 2>/dev/null; sleep 2
pkill -9 -f "[i]gn gazebo"; pkill -9 -f "[p]arameter_bridge"; pkill -9 -f "[m]aze_expl"
pkill -9 -f "[m]ission_evaluator"; pkill -9 -f "[t]ruth_path"
pkill -9 -f "[s]tate_est"; pkill -9 -f "[s]ensor_sim"; pkill -9 -f "[r]ed_target"
pkill -9 -f "[c]amera_monitor"; pkill -9 -f "[h]eartbeat"; pkill -9 -f "[r]os2 launch"
echo "KOSU BITTI (done=$DONE)"
if [[ -f ~/eval_results/eval_${LABEL}.md ]]; then
  grep 'Gorev basarisi' ~/eval_results/eval_${LABEL}.md
else
  echo 'Degerlendirme raporu uretilmedi'
fi
ls -la ~/eval_results/eval_${LABEL}.* 2>/dev/null
