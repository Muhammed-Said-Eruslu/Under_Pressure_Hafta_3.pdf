#!/bin/bash
source /opt/ros/humble/setup.bash
MODEL=~/ros2_ws/src/up_week3/models/auv/model.sdf
# Zemine YUKSEK surtunme ver
cat > /tmp/empty2.sdf <<'EOF'
<?xml version="1.0" ?>
<sdf version="1.8"><world name="empty_test">
  <physics name="1ms" type="ignored"><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
  <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>0 0 -1</direction></light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
      <surface><friction><ode><mu>100</mu><mu2>100</mu2></ode></friction></surface></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></visual>
  </link></model>
</world></sdf>
EOF
ign gazebo -s -r -v0 /tmp/empty2.sdf > /tmp/gz_diag2.log 2>&1 &
GZ=$!
sleep 8
# Fizik motorunu bildir
grep -iE "physics|dart|engine" /tmp/gz_diag2.log | head -3
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0 >/dev/null 2>&1
sleep 4
rp() { timeout 3 ign topic -e -t /auv/ground_truth -n 1 2>/dev/null | grep -A3 "position {" | head -4 | tr '\n' ' '; echo; }
echo "baslangic: $(rp)"
( for i in $(seq 1 40); do ign topic -t /auv/cmd_vel -m ignition.msgs.Twist -p "linear {x: 0.3}"; sleep 0.1; done ) >/dev/null 2>&1 &
PUB=$!
sleep 4
echo "4 sn sonra (x ~+1.2 olmali): $(rp)"
kill $PUB $GZ 2>/dev/null
echo DONE
