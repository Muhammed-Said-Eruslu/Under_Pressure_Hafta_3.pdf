#!/bin/bash
# Show a live controller parameter's velocity effect and invalid-value rejection.
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -eu
cd "$(dirname "$0")/.."
mkdir -p docs/olcum
log=/tmp/up_week3_param_demo.log
out=docs/olcum/param_etki.txt
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal \
  evaluator:=false gui:=false rviz:=false >"$log" 2>&1 &
launch_pid=$!
cleanup() {
  kill "$launch_pid" 2>/dev/null || true
  pkill -9 -f '[i]gn gazebo' || true
  pkill -9 -f '[p]arameter_bridge' || true
  pkill -9 -f '[m]aze_expl' || true
  pkill -9 -f '[s]tate_est' || true
  pkill -9 -f '[s]ensor_sim' || true
  pkill -9 -f '[r]ed_target' || true
  pkill -9 -f '[r]os2 launch' || true
}
trap cleanup EXIT

for _ in $(seq 1 60); do
  grep -q '\[EXPLORE\].* v=0.42 ' "$log" && break
  sleep 2
done
before=$(grep '\[EXPLORE\].* v=0.42 ' "$log" | tail -1)
[[ -n "$before" ]]
{
  echo 'Canli parametre etkisi - maze_a normal'
  echo 'Baslangic: cruise_speed=0.42 m/s'
  echo "$before"
  echo '$ ros2 param set /maze_explorer cruise_speed 0.20'
  ros2 param set /maze_explorer cruise_speed 0.20
} >"$out"

for _ in $(seq 1 40); do
  grep -q '\[EXPLORE\].* v=0.20 ' "$log" && break
  sleep 2
done
after=$(grep '\[EXPLORE\].* v=0.20 ' "$log" | tail -1)
[[ -n "$after" ]]
{
  echo "$after"
  echo '$ ros2 param get /maze_explorer cruise_speed'
  ros2 param get /maze_explorer cruise_speed
  echo '$ ros2 param set /maze_explorer safety_margin 0.0'
  ros2 param set /maze_explorer safety_margin 0.0 2>&1 || true
  echo '$ ros2 param get /maze_explorer safety_margin'
  ros2 param get /maze_explorer safety_margin
  echo '$ ros2 param set /maze_explorer cruise_speed 0.42'
  ros2 param set /maze_explorer cruise_speed 0.42
} >>"$out"
cat "$out"
