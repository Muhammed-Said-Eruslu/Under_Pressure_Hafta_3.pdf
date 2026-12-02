#!/bin/bash
# Kirmizi hedefin onune konan arac detektoru ateşliyor mu?
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
PKG=~/ros2_ws/src/up_week3
ign gazebo -s -r -v0 "$PKG/worlds/maze_a.sdf" > /tmp/gz_det.log 2>&1 &
GZ=$!
sleep 8
# Hedef maze_a'da ~(8.25,0.75). Araci 1.35 m batisina koy, doguya (hedefe) baktir.
ros2 run ros_gz_sim create -world up_maze_a -file "$PKG/models/auv/model.sdf" \
    -name auv -x 6.9 -y 0.75 -z 0.08 -Y 0 >/dev/null 2>&1
sleep 3
ros2 run ros_gz_bridge parameter_bridge \
  "/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image" >/tmp/det_br.log 2>&1 &
BR=$!
DYAML=$(ros2 pkg prefix up_week2)/share/up_week2/config/detector.yaml
ros2 run up_week2 red_target_detector --ros-args --params-file "$DYAML" >/tmp/det_node.log 2>&1 &
DET=$!
sleep 8
echo "=== detektor durum loglari ==="
grep -E "durum=" /tmp/det_node.log | tail -4
echo "=== /vision/target_detected ==="
timeout 4 ros2 topic echo /vision/target_detected --once 2>/dev/null
echo "=== /vision/target_offset (varsa) ==="
timeout 4 ros2 topic echo /vision/target_offset --once 2>/dev/null | grep -A4 "position:" | head -5
kill $BR $DET $GZ 2>/dev/null
pkill -9 -f "[i]gn gazebo"; pkill -9 -f "[p]arameter_bridge"; pkill -9 -f "[r]ed_target"
echo BITTI
