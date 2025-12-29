from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os

def generate_launch_description():
    os.environ['LD_LIBRARY_PATH'] = f"/opt/timoo_lidar_driver/lib:{os.environ.get('LD_LIBRARY_PATH', '')}"
    
    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument('cut_angle', default_value='-0.1', description='Cut angle for lidar'),
        DeclareLaunchArgument('points_topic', default_value='timoo_points', description='PointCloud topic name'),
        DeclareLaunchArgument('min_distance', default_value='0.2', description='Minimum detection distance'),
        DeclareLaunchArgument('max_distance', default_value='150.0', description='Maximum detection distance'),
        DeclareLaunchArgument('distance_resolution', default_value='0.5', description='Distance resolution'),
        DeclareLaunchArgument('udp_port', default_value='2368', description='UDP port for lidar data'),
        DeclareLaunchArgument('status_port', default_value='8603', description='Status port for lidar'),
        DeclareLaunchArgument('imu_port', default_value='65535', description='IMU port'),
        DeclareLaunchArgument('fixed_points_count', default_value='true', description='Fixed points count'),
        DeclareLaunchArgument('remove_invalid_points', default_value='false', description='Remove invalid points'),
        DeclareLaunchArgument('lidar_type', default_value='TIMOO16', description='Lidar type'),
        DeclareLaunchArgument('host_ip', default_value='192.168.1.106', description='Host IP address'),
        
        # Node
        Node(
            package='timoo_ros_driver',
            executable='timoo_ros_driver_node',
            name='timoo_ros_driver_node',
            output='screen',
            parameters=[{
                'cut_angle': LaunchConfiguration('cut_angle'),
                'points_topic': LaunchConfiguration('points_topic'),
                'min_distance': LaunchConfiguration('min_distance'),
                'max_distance': LaunchConfiguration('max_distance'),
                'distance_resolution': LaunchConfiguration('distance_resolution'),
                'udp_port': LaunchConfiguration('udp_port'),
                'status_port': LaunchConfiguration('status_port'),
                'imu_port': LaunchConfiguration('imu_port'),
                'fixed_points_count': LaunchConfiguration('fixed_points_count'),
                'remove_invalid_points': LaunchConfiguration('remove_invalid_points'),
                'lidar_type': LaunchConfiguration('lidar_type'),
                'host_ip': LaunchConfiguration('host_ip'),
            }]
        )
    ])
