#!/bin/bash
source /opt/ros/humble/setup.bash
MODEL=~/ros2_ws/src/up_week3/models/auv/model.sdf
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
ign gazebo -s -r -v0 /tmp/empty.sdf > /tmp/gz_td.log 2>&1 &
GZ=$!
sleep 8
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0 2>&1 | tail -1
sleep 4
echo "--- test A: /model/auv/cmd_vel ---"
ign topic -t /model/auv/cmd_vel -m ignition.msgs.Twist -p "linear {x: 0.4}" &
P1=$!
sleep 3
kill $P1 2>/dev/null
timeout 3 ign topic -e -t /auv/ground_truth -n 1 2>/dev/null | grep -A2 position | head -3
kill $GZ 2>/dev/null
wait $GZ 2>/dev/null
echo DONE
