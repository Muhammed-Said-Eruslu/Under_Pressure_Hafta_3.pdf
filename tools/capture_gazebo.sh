#!/bin/bash
# Capture the actual Gazebo Fortress GUI for a maze world.
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -eu
cd "$(dirname "$0")/.."
maze=${1:-a}
out=${2:-docs/img/maze_${maze}_gazebo.png}
world_path=${3:-worlds/maze_${maze}.sdf}
if [[ "$maze" != a && "$maze" != b ]]; then
  echo 'maze must be a or b' >&2
  exit 2
fi
if [[ ! -f "$world_path" ]]; then
  echo "world not found: $world_path" >&2
  exit 2
fi
mkdir -p "$(dirname "$out")"
xvfb-run -a -s '-screen 0 1400x900x24' bash -c '
  export LIBGL_ALWAYS_SOFTWARE=1
  ign gazebo -r -s "$3" >/tmp/up_week3_gazebo_server.log 2>&1 &
  server_pid=$!
  trap "kill $server_pid 2>/dev/null || true" EXIT
  sleep 5
  ign gazebo -g >/tmp/up_week3_gazebo_gui.log 2>&1 &
  gui_pid=$!
  sleep 20
  win=$(xdotool search --onlyvisible --name Gazebo | head -n 1)
  if [ -n "$win" ]; then
    xdotool windowsize "$win" 1400 900
    xdotool windowmove "$win" 0 0
    xdotool windowactivate "$win" 2>/dev/null || true
  fi
  sleep 8
  import -window root "$2"
  kill "$gui_pid" 2>/dev/null || true
' _ "$maze" "$out" "$world_path"
file "$out"
