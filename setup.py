import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mavlink_failsafe_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Isil Yuksel Tosun',
    maintainer_email='isilyukseltosun@example.com',
    description='MAVLink - ROS 2 Failsafe ve Telemetri Koprusu ile PyQt5 GCS',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = mavlink_failsafe_bridge.bridge_node:main',
            'gcs_node = mavlink_failsafe_bridge.gcs_node:main',
        ],
    },
)
