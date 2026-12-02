#!/bin/bash
# gpu_lidar'i farkli GL ayarlariyla dene.
source /opt/ros/humble/setup.bash
PKG=~/ros2_ws/src/up_week3
analyze() {
python3 -c "
import re,math
vals=[]
for line in open('/tmp/scan_raw.txt'):
    m=re.match(r'\s*ranges:\s*(\S+)', line)
    if m:
        t=m.group(1); vals.append(float('inf') if 'inf' in t else float(t))
fin=[v for v in vals if not math.isinf(v)]
print('  sonlu:',len(fin),'/',len(vals),' inf:',len(vals)-len(fin))
if fin: print('  min/max:', round(min(fin),2),'/',round(max(fin),2),' on(idx90):', ('inf' if math.isinf(vals[90]) else round(vals[90],2)))
"
}
run_test() {
  ign gazebo -s -r -v0 "$PKG/worlds/maze_a.sdf" > /tmp/gz_t.log 2>&1 &
  GZ=$!; sleep 8
  ros2 run ros_gz_sim create -world up_maze_a -file "$PKG/models/auv/model.sdf" \
      -name auv -x 0.75 -y 0.75 -z 0.08 -Y 1.5708 >/dev/null 2>&1
  sleep 4
  timeout 5 ign topic -e -t /scan -n 1 2>/dev/null > /tmp/scan_raw.txt
  analyze
  kill $GZ 2>/dev/null; sleep 1
  pkill -9 -f "[i]gn gazebo"; sleep 2
}
echo "=== TEST 1: LIBGL_ALWAYS_SOFTWARE=1 ==="
export LIBGL_ALWAYS_SOFTWARE=1
run_test
echo "=== TEST 2: + GALLIUM_DRIVER=llvmpipe ==="
export GALLIUM_DRIVER=llvmpipe
run_test
echo DONE
