import os
from glob import glob
from setuptools import setup

package_name = 'nomad_vision'

setup(
    name = package_name,
    version = '0.0.0',
    packages = []
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', 'vision.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='Joshua Aviles',
    author_email=Ja158@rice.edu,
    maintainer='Joshua Aviles',
    maintainer_email=Ja158@rice.edu,
    description='FPV Camera Node',
    license='TODO',
)
