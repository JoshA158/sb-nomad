import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'nomad_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/teleop.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Joshua Aviles',
    maintainer_email='Ja158@rice.edu',
    description='SB-Nomad robot teleop package',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		    'teleop = nomad_controller.teleop:main',
        ],
    },
)
