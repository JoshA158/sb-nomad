from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'nomad_slam'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joshua Aviles',
    maintainer_email='Ja158@rice.edu',
    description='SLAM configuration for Nomad',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            #'scan_relay = nomad_slam.scan_relay:main',
            'scan_rectifier = nomad_slam.scan_rectifier:main',
            'rf2o_laser_odometry_node = rf2o_laser_odometry.rf2o_laser_odometry:main',
            'async_slam_toolbox_node = slam_toolbox.async_slam_toolbox_node:main',
            'lifecycle_manager = nav2_lifecycle_manager.lifecycle_manager_slam:main',
        ],
    },
)
