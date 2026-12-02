#!/bin/bash
source /opt/ros/humble/setup.bash
MODEL=~/ros2_ws/src/up_week3/models/auv/model.sdf
ign gazebo -s -r -v0 /tmp/empty.sdf > /tmp/gz_diag.log 2>&1 &
GZ=$!
sleep 8
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0 >/dev/null 2>&1
sleep 4
# surekli komut: /auv/cmd_vel (DiffDrive <topic>)
( for i in $(seq 1 50); do
    ign topic -t /auv/cmd_vel -m ignition.msgs.Twist -p "linear {x: 0.5}" ; sleep 0.1
  done ) >/dev/null 2>&1 &
PUB=$!
sleep 3
echo "=== wheel_odom twist (teker donuyor mu?) ==="
timeout 3 ign topic -e -t /auv/wheel_odom -n 1 2>/dev/null | grep -A4 "twist" | head -8
echo "=== ground_truth pos (arac gidiyor mu?) ==="
timeout 3 ign topic -e -t /auv/ground_truth -n 1 2>/dev/null | grep -A2 position | head -3
kill $PUB 2>/dev/null
kill $GZ 2>/dev/null
echo DONE
