#!/bin/bash
source /opt/ros/humble/setup.bash
PKG=~/ros2_ws/src/up_week3
ign gazebo -s -r -v0 "$PKG/worlds/maze_a.sdf" > /tmp/gz_scan.log 2>&1 &
GZ=$!
sleep 8
ros2 run ros_gz_sim create -world up_maze_a -file "$PKG/models/auv/model.sdf" \
    -name auv -x 0.75 -y 0.75 -z 0.08 -Y 1.5708 >/dev/null 2>&1
sleep 3
ros2 run ros_gz_bridge parameter_bridge \
  "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan" >/tmp/scan_br.log 2>&1 &
BR=$!
sleep 4
echo "=== /scan ranges ozeti (arac 0.75,0.75 kuzeye bakar) ==="
timeout 5 ros2 topic echo /scan --once 2>/dev/null | python3 -c "
import sys,yaml
d=next(yaml.safe_load_all(sys.stdin))
r=d['ranges']; n=len(r)
import math
def valid(x): return [v for v in x if v and not math.isinf(v) and v<7.9]
print('toplam isin:', n)
print('sag(-90, idx0..30) min:', round(min(r[0:31]),2))
print('on(0, idx75..105) min:', round(min(r[75:106]),2))
print('sol(+90, idx150..180) min:', round(min(r[150:181]),2))
print('tum gecerli(<7.9) isin sayisi:', len(valid(r)))
print('ilk 10 range:', [round(v,2) for v in r[:10]])
print('orta 10 range:', [round(v,2) for v in r[85:95]])
"
echo "=== ign tarafinda scan ==="
timeout 4 ign topic -e -t /scan -n 1 2>/dev/null | grep -c "ranges"
kill $BR $GZ 2>/dev/null
pkill -9 -f "[i]gn gazebo"
echo BITTI
