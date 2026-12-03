"""
2. hafta: tek komutla tüm sistemi başlatır.

  ros2 launch up_week2 week2.launch.py [lighting:=normal|dim] [use_mover:=true|false]
                                       [params_file:=<yaml>] [path_file:=<yaml>]
                                       [gui:=true|false] [underwater:=true|false]

Başlatılanlar:
  - up_week1/week1.launch.py (DAHİL EDİLİR, kopyalanmaz): Gazebo dünyası,
    kamera/IMU köprüsü, heartbeat_publisher, heartbeat_subscriber, camera_monitor
  - week2_bridge: sim istatistikleri (Gazebo -> ROS) ve set_pose servisi  [use_mover:=true]
  - target_mover                                              [use_mover:=true]
  - red_target_detector (parametreler params_file'dan)

Aydınlatma: worlds/test_world_w2.sdf normal aydınlatmadır. lighting:=dim
verilirse bu dosya okunur, sahne ortam ışığı (scene/ambient) ile her ışığın
diffuse ve specular değerleri DIM_FACTOR (0.5) ile çarpılır ve sonuç geçici
dizine yazılıp Gazebo'ya o verilir. Böylece tek bir dünya kaynağı vardır.

params_file boş bırakılırsa aydınlatmaya göre config/detector.yaml veya
config/detector_dim.yaml seçilir.
"""

import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DIM_FACTOR = 0.5
WORLD_NAME = 'up_test_world'


def _scale_color(element, factor):
    """'r g b a' metnindeki r, g, b'yi factor ile çarpar (alfa aynı kalır)."""
    values = [float(v) for v in element.text.split()]
    values[:3] = [v * factor for v in values[:3]]
    element.text = ' '.join(f'{v:.4g}' for v in values)


def prepare_world(share, lighting):
    """Seçilen aydınlatmaya uygun dünya dosyasının yolunu döndürür."""
    source = os.path.join(share, 'worlds', 'test_world_w2.sdf')
    if lighting == 'normal':
        return source

    tree = ET.parse(source)
    world = tree.getroot().find('world')
    _scale_color(world.find('scene/ambient'), DIM_FACTOR)
    for light in world.iter('light'):
        for tag in ('diffuse', 'specular'):
            element = light.find(tag)
            if element is not None:
                _scale_color(element, DIM_FACTOR)

    out_dir = os.path.join(tempfile.gettempdir(), 'up_week2')
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, 'test_world_w2_dim.sdf')
    tree.write(out_path, encoding='utf-8', xml_declaration=True)
    return out_path


def launch_setup(context):
    share = get_package_share_directory('up_week2')
    lighting = LaunchConfiguration('lighting').perform(context)
    if lighting not in ('normal', 'dim'):
        raise RuntimeError(f"lighting 'normal' veya 'dim' olmali, verilen: '{lighting}'")

    params_file = LaunchConfiguration('params_file').perform(context)
    if not params_file:
        name = 'detector.yaml' if lighting == 'normal' else 'detector_dim.yaml'
        params_file = os.path.join(share, 'config', name)
    world_path = prepare_world(share, lighting)
    use_mover = LaunchConfiguration('use_mover')

    week1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('up_week1'), 'launch', 'week1.launch.py')),
        launch_arguments={
            'world': world_path,
            'gui': LaunchConfiguration('gui'),
            'underwater': LaunchConfiguration('underwater'),
        }.items())

    # Yalnızca hedef hareketi için gereken köprüler. '[' = Gazebo -> ROS.
    # Servis köprüsünde Gazebo tipi yazılmaz; SetEntityPose'dan çıkarılır.
    week2_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='week2_bridge',
        arguments=[
            f'/world/{WORLD_NAME}/stats@ros_gz_interfaces/msg/WorldStatistics'
            '[ignition.msgs.WorldStatistics',
            f'/world/{WORLD_NAME}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
        ],
        output='screen', condition=IfCondition(use_mover))

    target_mover = Node(
        package='up_week2', executable='target_mover', output='screen',
        parameters=[{
            'path_file': LaunchConfiguration('path_file').perform(context)
            or os.path.join(share, 'config', 'target_path.yaml'),
            'world_name': WORLD_NAME,
        }],
        condition=IfCondition(use_mover))

    detector = Node(
        package='up_week2', executable='red_target_detector', output='screen',
        parameters=[params_file])

    return [
        LogInfo(msg=f'[week2] aydinlatma={lighting}  dunya={world_path}  '
                    f'parametreler={params_file}'),
        week1, week2_bridge, target_mover, detector,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lighting', default_value='normal',
                              description='normal | dim (yaklasik yari parlaklik)'),
        DeclareLaunchArgument('use_mover', default_value='true',
                              description='true: hedef yol boyunca hareket eder, false: sabit'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Detektor parametre dosyasi '
                                          '(bos: aydinlatmaya gore secilir)'),
        DeclareLaunchArgument('path_file', default_value='',
                              description='Hedef yolu dosyasi (bos: config/target_path.yaml)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Gazebo arayuzu acilsin mi'),
        DeclareLaunchArgument('underwater', default_value='false',
                              description='1. haftanin su alti efekti (ek render yuku getirir)'),
        OpaqueFunction(function=launch_setup),
    ])
