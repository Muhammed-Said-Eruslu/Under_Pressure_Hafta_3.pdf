from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'up_week3'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf') + glob('worlds/*.info')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
        (os.path.join('share', package_name, 'models', 'auv'),
            glob('models/auv/*.sdf') + glob('models/auv/*.config')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammed Said Eruslu',
    maintainer_email='saideruslu0@gmail.com',
    description='Under Pressure AUV Team Week 3 Task',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sensor_sim = up_week3.sensor_sim:main',
            'state_estimator = up_week3.state_estimator:main',
            'maze_explorer = up_week3.maze_explorer:main',
            'mission_evaluator = up_week3.mission_evaluator:main',
            'truth_path = up_week3.truth_path:main',
        ],
    },
)
