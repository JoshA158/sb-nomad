import os
import glob
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # Low-latency Parameters for the Pi Camera Module 3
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

    # Locate and Include the Official Foxglove Bridge XML Launch File
    foxglove_bridge_dir = get_package_share_directory('foxglove_bridge')
    foxglove_bridge_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(foxglove_bridge_dir, 'launch', 'foxglove_bridge_launch.xml')
        ),
        # Low-latency Queue Size Argument to Prioritize Speed Over History
        launch_arguments={
            'port': '8765',
            'max_qos_depth': '1' 
        }.items()
    )

    # Return the Complete Execution Graph
    return LaunchDescription([
        camera_node,
        foxglove_bridge_launch
    ])
