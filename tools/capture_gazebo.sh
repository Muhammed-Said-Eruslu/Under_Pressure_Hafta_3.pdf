#!/bin/bash
# Capture the actual Gazebo Fortress GUI for a maze world.
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -eu
cd "$(dirname "$0")/.."
maze=${1:-a}
out=${2:-docs/img/maze_${maze}_gazebo.png}
if [[ "$maze" != a && "$maze" != b ]]; then
  echo 'maze must be a or b' >&2
  exit 2
fi
mkdir -p "$(dirname "$out")"
gui_world="/tmp/up_week3_${maze}_gui.sdf"
python3 - "$maze" "$gui_world" <<'PY'
import pathlib
import sys

maze, out = sys.argv[1:]
world = pathlib.Path(f'worlds/maze_{maze}.sdf').read_text()
gui = '''<gui fullscreen="0">
  <plugin filename="MinimalScene" name="3D View">
    <gz-gui>
      <property type="bool" key="showTitleBar">false</property>
      <property type="string" key="state">docked</property>
    </gz-gui>
    <engine>ogre2</engine><scene>scene</scene>
    <ambient_light>0.5 0.5 0.5</ambient_light>
    <background_color>0.8 0.8 0.8</background_color>
    <camera_pose>7.2 7.2 11.5 0 1.570796 0</camera_pose>
  </plugin>
  <plugin filename="GzSceneManager" name="Scene Manager">
    <gz-gui>
      <property key="resizable" type="bool">false</property>
      <property key="width" type="double">5</property>
      <property key="height" type="double">5</property>
      <property key="state" type="string">floating</property>
      <property key="showTitleBar" type="bool">false</property>
    </gz-gui>
  </plugin>
</gui>'''
pathlib.Path(out).write_text(world.replace('</world>', gui + '\n  </world>'))
PY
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
' _ "$maze" "$out" "$gui_world"
file "$out"
