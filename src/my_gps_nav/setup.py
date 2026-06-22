from setuptools import setup
import os
from glob import glob

package_name = 'my_gps_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        ('share/' + package_name,
            ['package.xml']),

        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),

        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tuan',
    maintainer_email='tuan@example.com',
    description='GPS IMU encoder odom package for ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gps_node = my_gps_nav.gps_node:main',
            'imu_node = my_gps_nav.imu_node:main',
            'encoder_odom_node = my_gps_nav.encoder_odom_node:main',
        ],
    },
)