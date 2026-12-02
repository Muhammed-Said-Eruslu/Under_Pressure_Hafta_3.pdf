#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
MAZE=${1:-a}
ros2 launch up_week3 week3.launch.py maze:=$MAZE gui:=false evaluator:=false \
    > /tmp/week3_run.log 2>&1 &
LP=$!
sleep 20
gt() { timeout 6 ros2 topic echo /auv/ground_truth --once 2>/dev/null \
  | grep -A2 "position:" | grep -E "x:|y:" | tr '\n' ' '; }
cmd() { timeout 6 ros2 topic echo /auv/cmd_vel --once 2>/dev/null \
  | grep -A4 "linear:" | grep -E "x:|z:" | head -2 | tr '\n' ' '; }
for i in 1 2 3 4 5 6 7; do
  echo "t~$((20+i*5))s  POS: $(gt)   CMD: $(cmd)"
  sleep 5
done
echo "=== explorer loglari ==="
grep -E "EXPLORE|APPROACH|GOREV|Takilma|kurtarma|Hedef|tespit" /tmp/week3_run.log | tail -10
kill $LP 2>/dev/null; sleep 2
pkill -9 -f "[i]gn gazebo"; pkill -9 -f "parameter_bridge"
pkill -9 -f "[r]ed_target"; pkill -9 -f "[m]aze_expl"; pkill -9 -f "[s]tate_est"; pkill -9 -f "[s]ensor_sim"
echo BITTI
