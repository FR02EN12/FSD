from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'parking_competition'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'maps'), [
            'parking_map.yaml',
            'parking_map.pgm',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FSD Team',
    maintainer_email='team@example.com',
    description='Map-based autonomous parking mission for zones A and B.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'command_mux = parking_competition.command_mux_node:main',
            'mission = parking_competition.mission_node:main',
            'path_controller = parking_competition.path_controller_node:main',
            'safety = parking_competition.safety_node:main',
            'xycar_motor_bridge = parking_competition.xycar_motor_bridge_node:main',
            'xycar_odometry = parking_competition.xycar_odometry_node:main',
        ],
    },
)
