#!/bin/bash
# Gazebo + arac + sensor + bridge duman testi (headless).
source /opt/ros/humble/setup.bash
PKG=~/ros2_ws/src/up_week3
WORLD=$PKG/worlds/maze_a.sdf
MODEL=$PKG/models/auv/model.sdf

cleanup() {
  kill $GZ_PID $BR_PID 2>/dev/null
  pkill -x parameter_bridge 2>/dev/null
  pkill -f "ign gazebo" 2>/dev/null
  sleep 1
}
trap cleanup EXIT

echo "### 1) Gazebo headless baslatiliyor"
ign gazebo -s -r -v1 "$WORLD" > /tmp/gz_smoke.log 2>&1 &
GZ_PID=$!
sleep 8

echo "### 2) Arac spawn ediliyor"
ros2 run ros_gz_sim create -world up_maze_a -file "$MODEL" \
    -name auv -x 0.75 -y 0.75 -z 0.08 -Y 1.5708 2>&1 | tail -3
sleep 3

echo "### 3) Bridge baslatiliyor"
ros2 run ros_gz_bridge parameter_bridge \
  "/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image" \
  "/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU" \
  "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan" \
  "/auv/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
  "/auv/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
  "/auv/contacts@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts" \
  > /tmp/bridge_smoke.log 2>&1 &
BR_PID=$!
sleep 4

echo "### 4) Topic listesi"
ros2 topic list | grep -E "camera|imu|scan|ground_truth|cmd_vel|contacts"

echo ""
echo "### 5) Yayin hizlari (3 sn)"
for t in /camera/image_raw /imu/data /scan /auv/ground_truth; do
  echo -n "  $t : "
  timeout 4 ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate" || echo "YAYIN YOK"
done

echo ""
echo "### 6) Baslangic ground_truth"
timeout 3 ros2 topic echo /auv/ground_truth --once 2>/dev/null | grep -A3 "position:" | head -4

echo ""
echo "### 7) 3 sn ileri komut (lin.x=0.3)"
timeout 3 ros2 topic pub -r 10 /auv/cmd_vel geometry_msgs/msg/Twist \
   "{linear: {x: 0.3}, angular: {z: 0.0}}" >/dev/null 2>&1
sleep 1
echo "### 8) Sonraki ground_truth (x artmali)"
timeout 3 ros2 topic echo /auv/ground_truth --once 2>/dev/null | grep -A3 "position:" | head -4

echo ""
echo "### 9) scan ornegi (ortadaki isin = ileri mesafe)"
timeout 3 ros2 topic echo /scan --once 2>/dev/null | grep -E "range_min|range_max|angle_min|angle_max" | head -4

echo ""
echo "### Gazebo log sonu:"
tail -5 /tmp/gz_smoke.log
echo "DUMAN TESTI BITTI"
