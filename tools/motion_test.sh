#!/bin/bash
# Arac hareket yonu dogrulama: ileri komut ileri mi gidiyor, donus isareti dogru mu.
source /opt/ros/humble/setup.bash
PKG=~/ros2_ws/src/up_week3
MODEL=$PKG/models/auv/model.sdf
# Bos bir test dunyasi (sadece zemin) kullan ki duvar engellemesin
cat > /tmp/empty.sdf <<'EOF'
<?xml version="1.0" ?>
<sdf version="1.8"><world name="empty_test">
  <physics name="1ms" type="ignored"><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
  <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <plugin filename="libignition-gazebo-imu-system.so" name="ignition::gazebo::systems::Imu"/>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>0 0 -1</direction></light>
  <model name="ground_plane"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></visual>
  </link></model>
</world></sdf>
EOF

cleanup() { kill $GZ_PID $BR_PID 2>/dev/null; pkill -f "ign gazebo" 2>/dev/null; sleep 1; }
trap cleanup EXIT

ign gazebo -s -r -v0 /tmp/empty.sdf > /tmp/gz_motion.log 2>&1 &
GZ_PID=$!
sleep 6
ros2 run ros_gz_sim create -world empty_test -file "$MODEL" -name auv -x 0 -y 0 -z 0.08 -Y 0 2>&1 | tail -1
sleep 3
ros2 run ros_gz_bridge parameter_bridge \
  "/auv/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
  "/auv/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
  "/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU" > /tmp/bridge_motion.log 2>&1 &
BR_PID=$!
sleep 4

read_pose() {
  timeout 3 ros2 topic echo /auv/ground_truth --once 2>/dev/null \
    | python3 -c "import sys,yaml,math; d=next(yaml.safe_load_all(sys.stdin)); p=d['pose']['pose']['position']; o=d['pose']['pose']['orientation']; yaw=math.atan2(2*(o['w']*o['z']),1-2*o['z']*o['z']); print(f\"x={p['x']:.3f} y={p['y']:.3f} yaw={math.degrees(yaw):.1f}deg\")"
}

echo "BASLANGIC (yaw=0, +x bakmali): $(read_pose)"
echo "--- 3 sn ILERI (linear.x=0.3) ---"
timeout 3 ros2 topic pub -r 20 /auv/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" >/dev/null 2>&1
echo "SONRA (x ~+0.9 artmali, y~0): $(read_pose)"
echo "--- 3 sn SOL DONUS (angular.z=0.5, +CCW) ---"
timeout 3 ros2 topic pub -r 20 /auv/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}" >/dev/null 2>&1
echo "SONRA (yaw ~+85deg artmali): $(read_pose)"
echo "MOTION TESTI BITTI"
