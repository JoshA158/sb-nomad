import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription

def generate_launch_description():
    teleop_node = Node(
        package='nomad_controller',
        executable='teleop',
        name='teleop',
        output='screen'
    )

    terminal_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='terminal',
        output='screen',
        prefix='xterm -e'
    )
    
    return LaunchDescription([
        teleop_node,
        terminal_node
    ])
