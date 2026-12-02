#!/bin/bash
source /opt/ros/humble/setup.bash
PKG=~/ros2_ws/src/up_week3
MODEL=$PKG/models/auv/model.sdf
cat > /tmp/empty.sdf <<'EOF'
<?xml version="1.0" ?>
<sdf version="1.8"><world name="empty_test">
  <physics name="1ms" type="ignored"><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
  <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>0 0 -1</direction></light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></visual>
  </link></model>
</world></sdf>
EOF
cleanup() { kill $GZ_PID 2>/dev/null; pkill -f "ign gazebo" 2>/dev/null; sleep 1; }
trap cleanup EXIT
ign gazebo -s -r -v0 /tmp/empty.sdf > /tmp/gz_dbg.log 2>&1 &
GZ_PID=$!
sleep 6
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0 2>&1 | tail -1
sleep 3
echo "=== ign topic listesi (cmd/odom) ==="
ign topic -l | grep -Ei "cmd_vel|odom|auv"
echo "=== /auv/cmd_vel bilgi (abone var mi) ==="
timeout 4 ign topic -i -t /auv/cmd_vel 2>&1 | head -20
echo "=== DOGRUDAN ign topic ile ileri komut (3 sn) ==="
timeout 3 ign topic -t /auv/cmd_vel -m ignition.msgs.Twist -p "linear {x: 0.4}" 2>&1 | head -2 &
sleep 3.5
echo "=== pozisyon (dogrudan ign ile) ==="
timeout 3 ign topic -e -t /auv/ground_truth -n 1 2>/dev/null | grep -A3 position | head -4
echo "DEBUG BITTI"
