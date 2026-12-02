#!/bin/bash
source /opt/ros/humble/setup.bash
MODEL=~/ros2_ws/src/up_week3/models/auv/model.sdf
# Zemin = ince KUTU (plane yerine) - DART temas/surtunme icin daha saglam
cat > /tmp/boxfloor.sdf <<'EOF'
<?xml version="1.0" ?>
<sdf version="1.8"><world name="empty_test">
  <physics name="1ms" type="ignored"><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
  <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>0 0 -1</direction></light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="c"><geometry><box><size>50 50 0.2</size></box></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
    <visual name="v"><geometry><box><size>50 50 0.2</size></box></geometry></visual>
    <pose>0 0 -0.1 0 0 0</pose>
  </link></model>
</world></sdf>
EOF
ign gazebo -s -r -v0 /tmp/boxfloor.sdf > /tmp/gz_diag3.log 2>&1 &
GZ=$!
sleep 8
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0 >/dev/null 2>&1
sleep 4
rp() { timeout 3 ign topic -e -t /auv/ground_truth -n 1 2>/dev/null | grep -A3 "position {" | head -4 | tr '\n' ' '; echo; }
echo "baslangic: $(rp)"
( for i in $(seq 1 40); do ign topic -t /auv/cmd_vel -m ignition.msgs.Twist -p "linear {x: 0.3}"; sleep 0.1; done ) >/dev/null 2>&1 &
PUB=$!
sleep 4
echo "4 sn ileri sonra (x ~+1.2 beklenir): $(rp)"
kill $PUB 2>/dev/null
( for i in $(seq 1 30); do ign topic -t /auv/cmd_vel -m ignition.msgs.Twist -p "angular {z: 0.6}"; sleep 0.1; done ) >/dev/null 2>&1 &
PUB=$!
sleep 3
echo "3 sn donus sonra (yaw degismeli): $(timeout 3 ign topic -e -t /auv/ground_truth -n 1 2>/dev/null | grep -A4 orientation | head -5 | tr '\n' ' ')"
kill $PUB $GZ 2>/dev/null
echo DONE
