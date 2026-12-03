"""
3. hafta: tek komutla tum sistemi baslatir.

  ros2 launch up_week3 week3.launch.py [maze:=a|b] [lighting:=normal|dim]
       [x:=.. y:=.. yaw:=..] [gui:=true|false] [rviz:=true|false]
       [evaluator:=true|false] [label:=..] [dropout_start:=-1.0]

Baslatilanlar:
  - up_week1/week1.launch.py (DAHIL EDILIR): Gazebo (maze dunyasi), kamera/IMU
    koprusu, heartbeat_publisher, heartbeat_subscriber, camera_monitor
  - auv araci (ros_gz_sim create ile spawn; baslangic pozu launch argumani)
  - ek kopru: /scan, /auv/cmd_vel, /auv/velocity_sensor_source, /auv/ground_truth,
    /auv/contacts, /clock
  - up_week2/red_target_detector (onceki paketten calistirilir)
  - up_week3: sensor_sim, state_estimator, maze_explorer, (mission_evaluator)

Aydinlatma: maze_<a|b>.sdf normaldir; lighting:=dim verilince sahne ortam isigi
ve isik siddetleri DIM_FACTOR ile olceklenip gecici dizine yazilir. Baslangic
konumu/yonu ve hedef konumu worlds/maze_<maze>.info'dan okunur (arguman verilmezse).
"""
import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DIM_FACTOR = 0.45


def _scale(elem, factor):
    """'r g b a' metnindeki rgb'yi factor ile carp."""
    vals = [float(v) for v in elem.text.split()]
    vals[:3] = [v * factor for v in vals[:3]]
    elem.text = ' '.join(f'{v:.4g}' for v in vals)


def prepare_world(src, lighting, maze):
    """Aydinlatmaya gore dunya dosyasi yolunu dondur (dim ise olcekle)."""
    if lighting == 'normal':
        return src
    tree = ET.parse(src)
    world = tree.getroot().find('world')
    amb = world.find('scene/ambient')
    if amb is not None:
        _scale(amb, DIM_FACTOR)
    # GUI gorunumu sensorlerden bagimsizdir; los sahnede de okunabilir kalsin.
    gui_ambient = world.find('gui/plugin/ambient_light')
    if gui_ambient is not None:
        gui_ambient.text = '0.5 0.5 0.5'
    gui_background = world.find('gui/plugin/background_color')
    if gui_background is not None:
        gui_background.text = '0.65 0.65 0.65'
    for light in world.iter('light'):
        for tag in ('diffuse', 'specular'):
            e = light.find(tag)
            if e is not None:
                _scale(e, DIM_FACTOR)
    out_dir = os.path.join(tempfile.gettempdir(), 'up_week3')
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f'maze_{maze}_dim.sdf')
    tree.write(out, encoding='utf-8', xml_declaration=True)
    return out


def read_info(path):
    """maze_<x>.info dosyasini anahtar: deger olarak oku."""
    info = {}
    with open(path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip()
    return info


def launch_setup(context):
    """Argumanlari cozup tum dugum/aksiyon listesini uret."""
    # WSL2'nin d3d12 GL katmaninda gpu_lidar derinlik render'i bozuk (tum isinlar
    # min mesafe doner). Saf yazilimsal GL'ye (llvmpipe) zorlayinca lidar dogru
    # calisir. Gazebo ve alt surecler bu ortami miras alir.
    os.environ['LIBGL_ALWAYS_SOFTWARE'] = '1'
    share = get_package_share_directory('up_week3')
    share2 = get_package_share_directory('up_week2')
    share1 = get_package_share_directory('up_week1')

    maze = LaunchConfiguration('maze').perform(context)
    if maze not in ('a', 'b'):
        raise RuntimeError(f"maze 'a' veya 'b' olmali, verilen: {maze}")
    lighting = LaunchConfiguration('lighting').perform(context)
    if lighting not in ('normal', 'dim'):
        raise RuntimeError(f"lighting 'normal' veya 'dim' olmali: {lighting}")

    world_src = os.path.join(share, 'worlds', f'maze_{maze}.sdf')
    world_name = f'up_maze_{maze}'
    world_path = prepare_world(world_src, lighting, maze)
    info = read_info(os.path.join(share, 'worlds', f'maze_{maze}.info'))

    def arg_or(name, key):
        v = LaunchConfiguration(name).perform(context)
        return v if v else info[key]

    x = arg_or('x', 'start_x')
    y = arg_or('y', 'start_y')
    yaw = arg_or('yaw', 'start_yaw')
    dropout = LaunchConfiguration('dropout_start').perform(context)
    label = LaunchConfiguration('label').perform(context) or f'{maze}_{lighting}'

    model = os.path.join(share, 'models', 'auv', 'model.sdf')
    det_yaml = os.path.join(
        share2, 'config', 'detector.yaml' if lighting == 'normal'
        else 'detector_dim.yaml')
    sim_time = {'use_sim_time': True}

    # 1. hafta launch'i: Gazebo + kamera/IMU koprusu + heartbeat + camera_monitor
    week1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share1, 'launch', 'week1.launch.py')),
        launch_arguments={
            'world': world_path,
            'gui': LaunchConfiguration('gui'),
            'underwater': 'false',
        }.items())

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', world_name, '-file', model, '-name', 'auv',
                   '-x', x, '-y', y, '-z', '0.08', '-Y', yaw])

    extra_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='week3_bridge',
        output='screen', parameters=[sim_time],
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/mag@sensor_msgs/msg/MagneticField[ignition.msgs.Magnetometer',
            '/auv/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/auv/velocity_sensor_source@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/auv/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/auv/contacts@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        ])

    detector = Node(
        package='up_week2', executable='red_target_detector', output='screen',
        parameters=[det_yaml, sim_time])
    sensor_sim = Node(
        package='up_week3', executable='sensor_sim', output='screen',
        parameters=[os.path.join(share, 'config', 'sensors.yaml'),
                    {'dropout_start': float(dropout)}])
    estimator = Node(
        package='up_week3', executable='state_estimator', output='screen',
        parameters=[os.path.join(share, 'config', 'estimator.yaml'),
                    {'start_x': float(x), 'start_y': float(y),
                     'start_yaw': float(yaw)}])
    explorer = Node(
        package='up_week3', executable='maze_explorer', output='screen',
        parameters=[os.path.join(share, 'config', 'controller.yaml'),
                    {'start_x': float(x), 'start_y': float(y),
                     'start_yaw': float(yaw)}])
    evaluator = Node(
        package='up_week3', executable='mission_evaluator', output='screen',
        condition=IfCondition(LaunchConfiguration('evaluator')),
        parameters=[sim_time, {
            'label': label, 'maze': maze, 'lighting': lighting,
            'target_x': float(info['target_x']),
            'target_y': float(info['target_y']),
            'target_distance': 1.0, 'timeout': 600.0,
            'out_dir': os.path.join(os.path.expanduser('~'), 'eval_results'),
        }])
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(share, 'config', 'week3.rviz')],
        parameters=[sim_time])
    truth_path = Node(
        package='up_week3', executable='truth_path', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[sim_time])

    return [
        LogInfo(msg=f'[week3] maze={maze} lighting={lighting} '
                    f'baslangic=({x},{y},{yaw}) hedef=({info["target_x"]},'
                    f'{info["target_y"]}) label={label}'),
        week1,
        TimerAction(period=4.0, actions=[spawn]),
        TimerAction(period=7.0, actions=[
            extra_bridge, detector, sensor_sim, estimator, explorer,
            evaluator, truth_path, rviz]),
    ]


def generate_launch_description():
    """Launch argumanlarini tanimla."""
    return LaunchDescription([
        DeclareLaunchArgument('maze', default_value='a',
                              description='Labirent secimi: a | b'),
        DeclareLaunchArgument('lighting', default_value='normal',
                              description='Aydinlatma: normal | dim'),
        DeclareLaunchArgument('x', default_value='',
                              description='Baslangic x (bos: maze.info)'),
        DeclareLaunchArgument('y', default_value='',
                              description='Baslangic y (bos: maze.info)'),
        DeclareLaunchArgument('yaw', default_value='',
                              description='Baslangic yaw rad (bos: maze.info)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Gazebo arayuzu'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='RViz goruntuleme'),
        DeclareLaunchArgument('evaluator', default_value='false',
                              description='mission_evaluator calissin mi'),
        DeclareLaunchArgument('label', default_value='',
                              description='Degerlendirme etiketi'),
        DeclareLaunchArgument('dropout_start', default_value='-1.0',
                              description='DVL kesinti baslangici (sim s), <0 kapali'),
        OpaqueFunction(function=launch_setup),
    ])
