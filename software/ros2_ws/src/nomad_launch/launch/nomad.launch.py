import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    controller_pkg_share = get_package_share_directory('nomad_controller')
    teleop_launch_path = os.path.join(controller_pkg_share, 'launch', 'teleop.launch.py')

    vision_pkg_share = get_package_share_directory('nomad_vision')
    vision_launch_path = os.path.join(vision_pkg_share, 'launch', 'vision.launch.py')

    slam_pkg_share = get_package_share_directory('nomad_slam')
    slam_launch_path = os.path.join(slam_pkg_share, 'launch', 'slam.launch.py')

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(teleop_launch_path)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(vision_launch_path)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(slam_launch_path))
    ])
