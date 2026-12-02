#!/bin/bash
# Tam sistem entegrasyon kontrolu (headless).
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
MAZE=${1:-a}
ros2 launch up_week3 week3.launch.py maze:=$MAZE gui:=false evaluator:=false \
    > /tmp/week3_run.log 2>&1 &
LP=$!
echo "launch PID=$LP, baslatiliyor (25s)..."
sleep 25

gt() { timeout 3 ros2 topic echo /auv/ground_truth --once 2>/dev/null \
  | grep -A2 "position:" | head -3 | tr '\n' ' '; echo; }

echo "=== topic listesi ==="
ros2 topic list 2>/dev/null | grep -E "odometry|explorer|mission|cmd_vel|scan|vision|clock|dvl" | sort
echo "=== t=25s konum ==="; gt
echo "=== cmd_vel hizi (arac suruyor mu) ==="
timeout 4 ros2 topic hz /auv/cmd_vel 2>/dev/null | grep -m1 "average rate" || echo "CMD YOK"
echo "=== odometry/filtered hizi ==="
timeout 4 ros2 topic hz /odometry/filtered 2>/dev/null | grep -m1 "average rate" || echo "FILT YOK"
echo "=== explorer/state_estimator loglari ==="
grep -E "maze_explorer|state_estimator|EXPLORE|APPROACH|GOREV|Takilma|carpisma|basladi" /tmp/week3_run.log | tail -12

sleep 35
echo ""
echo "=== t=60s konum (ilerledi mi?) ==="; gt
echo "=== explorer log (son) ==="
grep -E "maze_explorer|APPROACH|GOREV|Takilma|kurtarma|Hedef" /tmp/week3_run.log | tail -8
echo "=== hata var mi ==="
grep -iE "error|traceback|exception|not found|no module" /tmp/week3_run.log | grep -viE "render|ogre|fuel|TF_|frame" | head -8

kill $LP 2>/dev/null
sleep 2
pkill -9 -f "[i]gn gazebo" 2>/dev/null
pkill -9 -f "parameter_bridge" 2>/dev/null
pkill -9 -f "[r]ed_target_detector" 2>/dev/null
pkill -9 -f "[m]aze_explorer" 2>/dev/null
pkill -9 -f "[s]tate_estimator" 2>/dev/null
pkill -9 -f "[s]ensor_sim" 2>/dev/null
echo "BITTI"
