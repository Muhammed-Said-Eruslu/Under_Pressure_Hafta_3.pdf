from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'up_week2'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammed Said Eruslu',
    maintainer_email='saideruslu0@gmail.com',
    description='Under Pressure AUV Team Week 2 Task',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'red_target_detector = up_week2.red_target_detector:main',
            'target_mover = up_week2.target_mover:main',
            'detection_evaluator = up_week2.detection_evaluator:main',
        ],
    },
)
