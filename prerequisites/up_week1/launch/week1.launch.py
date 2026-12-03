"""Gazebo dünyasını, köprüyü ve up_week1 düğümlerini tek seferde başlatır."""

import os
import signal
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _read_cmdline(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            return f.read().replace(b'\0', b' ').decode(errors='replace').strip()
    except OSError:
        return ''


def _parent_pid(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            # "pid (comm) state ppid ..." -> comm boşluk içerebilir, ')' sonrasına bak
            return int(f.read().rsplit(')', 1)[1].split()[1])
    except (OSError, IndexError, ValueError):
        return -1


def kill_orphan_gazebo():
    """
    Önceki oturumdan sahipsiz kalan Gazebo sunucu/arayüz süreçlerini kapatır.

    'ign gazebo' başlatıcısı (Ruby) sunucu ve arayüzü ayrı süreç gruplarında
    çalıştırır. Terminal penceresi kapatılınca (SIGHUP) başlatıcı ölür ama
    'ign gazebo server' ve 'ign gazebo gui' yaşamaya devam eder. Yeni açılışta
    aynı up_test_world'ün ikinci bir sunucusu başlar; iki sunucu aynı
    /camera/image_raw topic'ine yayın yapar ve WSL2'nin yazılımsal render'ı
    boğulur -> Gazebo arayüzünde ve rqt'de görüntü gelmez.
    Yalnızca ebeveyni artık Gazebo başlatıcısı olmayan (sahipsiz) ve bu
    kullanıcıya ait süreçler kapatılır; çalışan başka bir oturuma dokunulmaz.
    """
    uid = os.getuid()
    orphans = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            if os.stat(f'/proc/{pid}').st_uid != uid:
                continue
        except OSError:
            continue
        cmd = _read_cmdline(pid)
        if cmd not in ('ign gazebo server', 'ign gazebo gui'):
            continue
        if 'gazebo' not in _read_cmdline(_parent_pid(pid)):
            orphans.append(pid)

    if not orphans:
        return
    print(f'[week1.launch] Onceki oturumdan kalan {len(orphans)} sahipsiz Gazebo '
          f'sureci kapatiliyor: {orphans}', flush=True)
    for pid in orphans:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    deadline = time.time() + 5.0
    while time.time() < deadline and any(os.path.exists(f'/proc/{p}') for p in orphans):
        time.sleep(0.2)
    for pid in orphans:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass


def _sighup_as_sigint(signum, frame):
    """Terminal penceresi kapatılınca Ctrl+C gibi düzgün kapanış başlat."""
    os.kill(os.getpid(), signal.SIGINT)


def generate_launch_description():
    kill_orphan_gazebo()
    signal.signal(signal.SIGHUP, _sighup_as_sigint)

    pkg_share = get_package_share_directory('up_week1')
    world_path = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    underwater = LaunchConfiguration('underwater')

    # Başka paketler (ör. up_week2) bu launch'ı dahil edip kendi dünyasını verebilsin.
    world_arg = DeclareLaunchArgument(
        'world', default_value=os.path.join(pkg_share, 'worlds', 'test_world.sdf'),
        description='Yuklenecek SDF dunya dosyasinin tam yolu')
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='true: Gazebo sunucu + arayuz, false: yalnizca sunucu (headless)')
    underwater_arg = DeclareLaunchArgument(
        'underwater', default_value='true',
        description='true: derinlik koprusu + underwater_effect (/camera/underwater)')

    # Gazebo Fortress: arayüzlü veya yalnızca sunucu.
    # Arayüz varsayılan olarak ogre2 kullanır; ogre2 WSL2'nin D3D12 OpenGL
    # katmanında GL3PlusTextureGpu::copyTo hatasıyla çöküyor. Sensörlerle aynı
    # motor (ogre) seçilerek arayüz kararlı hale getirildi.
    # nohup: terminal kapanınca 'ign' başlatıcısı SIGHUP ile anında ölüp sunucu ve
    # arayüzü sahipsiz bırakmasın; kapanışı launch SIGINT göndererek yönetir.
    gazebo_with_gui = ExecuteProcess(
        cmd=['nohup', 'ign', 'gazebo', '-r', '--render-engine-gui', 'ogre', world_path],
        output='screen',
        condition=IfCondition(gui))
    gazebo_server_only = ExecuteProcess(
        cmd=['nohup', 'ign', 'gazebo', '-r', '-s', world_path],
        output='screen',
        condition=UnlessCondition(gui))

    # Tek yönlü köprüler: '[' = Gazebo -> ROS, ']' = ROS -> Gazebo
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            # Hidrodinamik eklentisinin okyanus akıntısı (m/s, dünya çerçevesi)
            '/ocean_current@geometry_msgs/msg/Vector3]ignition.msgs.Vector3d',
        ],
        output='screen')

    heartbeat_pub = Node(
        package='up_week1', executable='heartbeat_publisher', output='screen')
    heartbeat_sub = Node(
        package='up_week1', executable='heartbeat_subscriber', output='screen')
    camera_monitor = Node(
        package='up_week1', executable='camera_monitor', output='screen')

    # Su görünümü: derinlik köprüsü ayrı tutulur; kapalıyken Gazebo'da derinlik
    # topic'inin abonesi olmadığı için derinlik kamerası render edilmez.
    depth_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='depth_bridge',
        arguments=['/camera/depth@sensor_msgs/msg/Image[ignition.msgs.Image'],
        output='screen',
        condition=IfCondition(underwater))
    underwater_effect = Node(
        package='up_week1', executable='underwater_effect', output='screen',
        condition=IfCondition(underwater))

    return LaunchDescription([
        world_arg,
        gui_arg,
        underwater_arg,
        gazebo_with_gui,
        gazebo_server_only,
        bridge,
        depth_bridge,
        heartbeat_pub,
        heartbeat_sub,
        camera_monitor,
        underwater_effect,
    ])
