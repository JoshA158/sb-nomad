import os
import glob
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
# THE CASE-SENSITIVE FIX: Explicitly import XMLLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # 1. Low-latency parameters for the Pi Camera Module 3
    camera_node = Node(
        package='camera_ros',
        executable='camera_node',
        name='camera',
        output='screen',
        parameters=[{
            'width': 640,
            'height': 480,
            'role': 'viewfinder',          
            'FrameDurationLimits': "[66666,66666]" 
        }]
    )

    # 2. Locate and include the official Foxglove Bridge XML launch file
    foxglove_bridge_dir = get_package_share_directory('foxglove_bridge')
    foxglove_bridge_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(foxglove_bridge_dir, 'launch', 'foxglove_bridge_launch.xml')
        ),
        # Pass low-latency queue size argument to prioritize speed over history
        launch_arguments={
            'port': '8765',
            'max_qos_depth': '1' 
        }.items()
    )

    # 3. Return the complete execution graph
    return LaunchDescription([
        camera_node,
        foxglove_bridge_launch
    ])
