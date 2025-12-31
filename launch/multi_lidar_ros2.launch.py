from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
import os

def generate_launch_description():
    os.environ['LD_LIBRARY_PATH'] = f"/opt/timoo_lidar_driver/lib:{os.environ.get('LD_LIBRARY_PATH', '')}"
    
    return LaunchDescription([
        # 雷达1 - 立即启动
        Node(
            package='timoo_ros_driver',
            node_executable='timoo_ros_driver_node',
            node_name='timoo_ros_driver_node',
            node_namespace='lidar1',
            output='screen',
            parameters=[{
                'cut_angle': -0.1,
                'min_distance': 0.2,
                'max_distance': 150.0,
                'udp_port': 2368,
                'status_port': 8603,
                'imu_port': 65535,
                'fixed_points_count': True,
                'remove_invalid_points': False,
                'lidar_type': 'TIMOO16',
                'host_ip': '192.168.1.106',
                'points_topic': 'timoo_points',
            }]
        ),
        
        # 雷达2 - 延迟2秒启动
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='timoo_ros_driver',
                    node_executable='timoo_ros_driver_node',
                    node_name='timoo_ros_driver_node',
                    node_namespace='lidar2',
                    output='screen',
                    parameters=[{
                        'cut_angle': -0.1,
                        'min_distance': 0.2,
                        'max_distance': 150.0,
                        'udp_port': 2369,
                        'status_port': 8604,
                        'imu_port': 65536,
                        'fixed_points_count': True,
                        'remove_invalid_points': False,
                        'lidar_type': 'TIMOO16',
                        'host_ip': '192.168.1.106',
                        'points_topic': 'timoo_points',
                    }]
                )
            ]
        ),
        
        # 雷达3 - 延迟4秒启动
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='timoo_ros_driver',
                    node_executable='timoo_ros_driver_node',
                    node_name='timoo_ros_driver_node',
                    node_namespace='lidar3',
                    output='screen',
                    parameters=[{
                        'cut_angle': -0.1,
                        'min_distance': 0.2,
                        'max_distance': 150.0,
                        'udp_port': 2370,
                        'status_port': 8605,
                        'imu_port': 6553,
                        'fixed_points_count': True,
                        'remove_invalid_points': False,
                        'lidar_type': 'TIMOO16',
                        'host_ip': '192.168.1.106',
                        'points_topic': 'timoo_points',
                    }]
                )
            ]
        )
    ])
