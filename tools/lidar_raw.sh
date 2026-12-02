#!/bin/bash
source /opt/ros/humble/setup.bash
PKG=~/ros2_ws/src/up_week3
ign gazebo -s -r -v2 "$PKG/worlds/maze_a.sdf" > /tmp/gz_lraw.log 2>&1 &
GZ=$!
sleep 8
ros2 run ros_gz_sim create -world up_maze_a -file "$PKG/models/auv/model.sdf" \
    -name auv -x 0.75 -y 0.75 -z 0.08 -Y 1.5708 >/dev/null 2>&1
sleep 4
echo "=== gazebo log: lidar/gpu/render hatalari ==="
grep -iE "lidar|gpu|render|ogre|laser|sensor" /tmp/gz_lraw.log | grep -iE "error|fail|warn|cannot|unable|invalid" | head -10
echo "=== ign /scan ham (ilk kayit, count + ortalama) ==="
timeout 5 ign topic -e -t /scan -n 1 2>/dev/null > /tmp/scan_raw.txt
echo "count alani:"; grep -E "count:" /tmp/scan_raw.txt | head -3
echo "ranges satir sayisi:"; grep -c "ranges:" /tmp/scan_raw.txt
echo "ilk ranges degerleri:"; grep -A1 "ranges:" /tmp/scan_raw.txt | grep -vE "ranges:" | head -8
kill $GZ 2>/dev/null; pkill -9 -f "[i]gn gazebo"
echo BITTI
