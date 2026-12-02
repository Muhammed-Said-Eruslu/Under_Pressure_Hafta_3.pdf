#!/bin/bash
# EKF (odom) ile gercek konumu (ground truth) yan yana izle.
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
MAZE=${1:-a}
DUR=${2:-100}
ros2 launch up_week3 week3.launch.py maze:=$MAZE gui:=false evaluator:=false \
    > /tmp/w3both.log 2>&1 &
LP=$!
sleep 22
pose() {
  timeout 5 ros2 topic echo "$1" --once 2>/dev/null | python3 -c "
import sys,yaml,math
try:
  d=next(yaml.safe_load_all(sys.stdin))
  p=d['pose']['pose']['position']; o=d['pose']['pose']['orientation']
  yaw=math.degrees(math.atan2(2*(o['w']*o['z']),1-2*o['z']*o['z']))
  print(f\"({p['x']:.2f},{p['y']:.2f},{yaw:.0f})\")
except Exception: print('-')
"
}
N=$(( (DUR-22)/8 ))
for i in $(seq 1 $N); do
  echo "t~$((22+i*8))s  GERCEK: $(pose /auv/ground_truth)   EKF: $(pose /odometry/filtered)   HAM: $(pose /odometry/raw)"
  sleep 8
done
echo "=== gorev/tespit loglari ==="
grep -E "GOREV|APPROACH|tespit=|Hedef tolerans|carpisma" /tmp/w3both.log | tail -8
kill $LP 2>/dev/null; sleep 2
pkill -9 -f "[i]gn gazebo"; pkill -9 -f parameter_bridge; pkill -9 -f "[r]ed_target"; pkill -9 -f "[m]aze_expl"; pkill -9 -f "[s]tate_est"; pkill -9 -f "[s]ensor_sim"
echo BITTI
