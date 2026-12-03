#!/bin/bash
# A running mission's real RViz window: estimated and ground-truth paths.
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -eu
cd "$(dirname "$0")/.."
out=${1:-docs/img/rviz_gercek.png}
wait_sec=${2:-55}
mkdir -p "$(dirname "$out")"
xvfb-run -a -s '-screen 0 1400x900x24' bash -c '
  source /opt/ros/humble/setup.bash
  source "$HOME/ros2_ws/install/setup.bash"
  export LIBGL_ALWAYS_SOFTWARE=1
  ros2 run up_week3 truth_path --ros-args -p use_sim_time:=true \
    > /tmp/up_week3_truth_rviz.log 2>&1 &
  truth_pid=$!
  rviz2 -d config/week3.rviz --ros-args -p use_sim_time:=true \
    > /tmp/up_week3_rviz.log 2>&1 &
  rviz_pid=$!
  trap "kill $rviz_pid $truth_pid 2>/dev/null || true" EXIT
  sleep "$2"
  import -window root "$1"
' _ "$out" "$wait_sec"
file "$out"
