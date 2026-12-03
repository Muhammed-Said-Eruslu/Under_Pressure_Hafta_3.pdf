#!/bin/bash
# Five-second DVL interruption with independent absolute-time error sampling.
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -eu
cd "$(dirname "$0")/.."
mkdir -p docs/olcum
log=/tmp/up_week3_dropout_audit.log
ros2 launch up_week3 week3.launch.py maze:=a lighting:=dim \
  dropout_start:=35 evaluator:=false gui:=false rviz:=false >"$log" 2>&1 &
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
timeout 180 python3 tools/dropout_audit.py docs/olcum/dvl_kesinti
sed -n '/DVL kesintisi basladi/,$p' "$log" | \
  grep -E 'DVL kesintisi|DVL yayini|DVL 2s|DVL verisi geri' \
  >docs/olcum/dvl_kesinti_log.txt
cat docs/olcum/dvl_kesinti_log.txt
