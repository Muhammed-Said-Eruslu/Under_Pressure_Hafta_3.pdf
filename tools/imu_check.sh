#!/bin/bash
source /opt/ros/humble/setup.bash
MODEL=~/ros2_ws/src/up_week3/models/auv/model.sdf
cat > /tmp/boxfloor.sdf <<'EOF'
<?xml version="1.0" ?>
<sdf version="1.8"><world name="empty_test">
  <physics name="1ms" type="ignored"><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
  <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <plugin filename="libignition-gazebo-imu-system.so" name="ignition::gazebo::systems::Imu"/>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>0 0 -1</direction></light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="c"><geometry><box><size>50 50 0.2</size></box></geometry></collision>
    <visual name="v"><geometry><box><size>50 50 0.2</size></box></geometry></visual>
    <pose>0 0 -0.1 0 0 0</pose>
  </link></model>
</world></sdf>
EOF
ign gazebo -s -r -v0 /tmp/boxfloor.sdf > /tmp/gz_imu.log 2>&1 &
GZ=$!
sleep 7
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0.7854 >/dev/null 2>&1
sleep 3
ros2 run ros_gz_bridge parameter_bridge \
  "/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU" \
  "/auv/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
  "/dvl/twist@geometry_msgs/msg/TwistStamped" \
  "/auv/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" >/tmp/imu_br.log 2>&1 &
BR=$!
sleep 4
imu_yaw() { timeout 4 ros2 topic echo /imu/data --once 2>/dev/null | python3 -c "
import sys,yaml,math
d=next(yaml.safe_load_all(sys.stdin)); o=d['orientation']
print('imu_yaw=%.1f deg  quat=(%.3f,%.3f,%.3f,%.3f)'%(math.degrees(math.atan2(2*(o['w']*o['z']+o['x']*o['y']),1-2*(o['y']**2+o['z']**2))),o['x'],o['y'],o['z'],o['w']))
"; }
gt_yaw() { timeout 4 ros2 topic echo /auv/ground_truth --once 2>/dev/null | python3 -c "
import sys,yaml,math
d=next(yaml.safe_load_all(sys.stdin)); o=d['pose']['pose']['orientation']
print('gt_yaw=%.1f deg'%math.degrees(math.atan2(2*(o['w']*o['z']+o['x']*o['y']),1-2*(o['y']**2+o['z']**2))))
"; }
echo "SPAWN yaw=45 deg beklenir:"
echo "  $(imu_yaw)   $(gt_yaw)"
echo "--- 4s sol donus (angular.z=0.4) ---"
timeout 4 ros2 topic pub -r 20 /auv/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.4}}" >/dev/null 2>&1
echo "  $(imu_yaw)   $(gt_yaw)"
echo "--- IMU orientation reference kontrolu (w=1 ise orientation YOK) ---"
kill $BR $GZ 2>/dev/null; pkill -9 -f "[i]gn gazebo"
echo BITTI
