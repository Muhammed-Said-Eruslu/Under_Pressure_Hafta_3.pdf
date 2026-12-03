from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'up_week1'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'worlds'),
            glob(os.path.join('worlds', '*.sdf'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammed Said Eruslu',
    maintainer_email='muhammedsaid@example.com',
    description='Under Pressure AUV Team Week 1 Task',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'heartbeat_publisher = up_week1.heartbeat_publisher:main',
            'heartbeat_subscriber = up_week1.heartbeat_subscriber:main',
            'camera_monitor = up_week1.camera_monitor:main',
            'underwater_effect = up_week1.underwater_effect:main',
        ],
    },
)
