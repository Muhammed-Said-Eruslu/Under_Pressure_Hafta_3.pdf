#!/bin/bash
source /opt/ros/humble/setup.bash
W=$(find /usr/share -iname "diff_drive.sdf" 2>/dev/null | head -1)
echo "world: $W"
ign gazebo -s -r -v0 "$W" > /tmp/gz_demo.log 2>&1 &
GZ=$!
sleep 8
echo "cmd_vel topicleri:"; ign topic -l 2>/dev/null | grep cmd_vel
echo "mavi arac baslangic pozu:"; ign model -m vehicle_blue -p 2>/dev/null | grep -A3 "Pose" | head -4
( for i in $(seq 1 40); do ign topic -t /model/vehicle_blue/cmd_vel -m ignition.msgs.Twist -p "linear {x: 0.5}"; sleep 0.1; done ) >/dev/null 2>&1 &
PUB=$!
sleep 4
echo "4 sn sonra mavi arac pozu:"; ign model -m vehicle_blue -p 2>/dev/null | grep -A3 "Pose" | head -4
kill $PUB $GZ 2>/dev/null
echo DONE
