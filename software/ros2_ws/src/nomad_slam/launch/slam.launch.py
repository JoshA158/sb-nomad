from launch import LaunchDescription
from launch_ros.actions import Node, LifecycleNode
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')
    nomad_slam_dir = get_package_share_directory('nomad_slam')

    ydlidar_params = os.path.join(ydlidar_dir, 'params', 'Tmini.yaml')
    slam_params = os.path.join(nomad_slam_dir, 'config', 'slam_toolbox_params.yaml')

    # YDLidar driver
    driver_node = LifecycleNode(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[ydlidar_params],
        namespace='/'
    )

    # Lifecycle manager for YDLidar
    ydlidar_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_lidar',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['ydlidar_ros2_driver_node']
        }]
    )

    # Static TF: base_link → laser_frame
    base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_laser',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.02',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser_frame'
        ]
    )

    # QoS relay: bridges BEST_EFFORT /scan to RELIABLE /scan_reliable
    scan_relay = Node(
        package='nomad_slam',
        executable='scan_relay',
        name='scan_relay',
        output='screen'
    )

    # rf2o laser odometry: publishes odom → base_link from scan data
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan_rectified',
            'odom_topic': '/odom',
            'publish_tf': True,
            'base_frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 10.0,
        }]
    )

    # SLAM Toolbox
    slam_toolbox = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='async_slam_toolbox_node',
        parameters=[slam_params],
        output='screen',
        namespace='/'
    )

    # Lifecycle manager for SLAM Toolbox
    slam_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['async_slam_toolbox_node'],
            'bond_timeout': 0.0
        }]
    )

    return LaunchDescription([
        driver_node,
        ydlidar_lifecycle_manager,
        base_to_laser,
        scan_relay,
        rf2o,
        slam_toolbox,
        slam_lifecycle_manager,
    ])
