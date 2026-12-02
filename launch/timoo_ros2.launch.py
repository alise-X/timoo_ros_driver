from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
import os

def generate_launch_description():
    return LaunchDescription([
        # 配置驱动库路径（更规范的launch写法，替代os.environ）
        SetEnvironmentVariable(
            name='LD_LIBRARY_PATH',
            value=f"/opt/timoo_lidar_driver/lib:{os.environ.get('LD_LIBRARY_PATH', '')}"
        ),

        # 基础分帧与距离参数
        DeclareLaunchArgument('cut_angle', default_value='180.0', description='Cut angle for lidar'),
        DeclareLaunchArgument('min_distance', default_value='0.2', description='Minimum detection distance'),
        DeclareLaunchArgument('max_distance', default_value='150.0', description='Maximum detection distance'),
        DeclareLaunchArgument('distance_resolution', default_value='0.25', description='Distance resolution'),

        # 端口配置
        DeclareLaunchArgument('udp_port', default_value='2368', description='UDP port for lidar data'),
        DeclareLaunchArgument('status_port', default_value='8603', description='Status port for lidar'),
        DeclareLaunchArgument('imu_port', default_value='65535', description='IMU port'),

        # 点云组织与过滤
        DeclareLaunchArgument('fixed_points_count', default_value='true', description='Fixed points count'),
        DeclareLaunchArgument('remove_invalid_points', default_value='false', description='Remove invalid points'),
        DeclareLaunchArgument('organize_cloud', default_value='false', description='Organize cloud by ring'),

        # 雷达型号与网络
        DeclareLaunchArgument('lidar_type', default_value='TIMOO16', description='Lidar type'),
        DeclareLaunchArgument('host_ip', default_value='', description='Host IP address'),
        DeclareLaunchArgument('frame_id', default_value='timoo', description='Point cloud frame id'),

        # 水平角度范围
        DeclareLaunchArgument('min_angle', default_value='0.0', description='Min horizontal angle'),
        DeclareLaunchArgument('max_angle', default_value='360.0', description='Max horizontal angle'),

        # 时间与IMU
        DeclareLaunchArgument('use_gps_clock', default_value='false', description='Use GPS clock'),
        DeclareLaunchArgument('use_tail_time', default_value='false', description='Use tail timestamp'),
        DeclareLaunchArgument('use_imu_data', default_value='false', description='Enable IMU data publish'),

        # 单层Scan输出
        DeclareLaunchArgument('publish_scan_topic', default_value='true', description='publish scan topic'),
        DeclareLaunchArgument('scan_topic_name', default_value='/scan', description='scan topic name'),
        DeclareLaunchArgument('scan_choosed_ring', default_value='8', description='scan choosed ring 0~15'),
        DeclareLaunchArgument('scan_resolution', default_value='0.0035', description='scan resolution'),

        # 去噪配置
        DeclareLaunchArgument('denoise_enable', default_value='false', description='Enable denoise filter'),
        DeclareLaunchArgument('denoise_line', default_value='[]', description='Denoise ring list'),
        DeclareLaunchArgument('denoise_threshold', default_value='[1.0,1.0,1.0,1.0]', description='Denoise threshold list'),

        # 调试与日志
        DeclareLaunchArgument('debug_mode', default_value='false', description='Debug mode'),
        DeclareLaunchArgument('log_path', default_value='', description='Log file path'),

        # 启动节点
        Node(
            package='timoo_ros_driver',
            executable='timoo_ros_driver_node',
            name='timoo_ros_driver_node',
            output='screen',
            parameters=[{
                # 基础分帧与距离
                'cut_angle': LaunchConfiguration('cut_angle'),
                'min_distance': LaunchConfiguration('min_distance'),
                'max_distance': LaunchConfiguration('max_distance'),
                'distance_resolution': LaunchConfiguration('distance_resolution'),

                # 端口
                'udp_port': LaunchConfiguration('udp_port'),
                'status_port': LaunchConfiguration('status_port'),
                'imu_port': LaunchConfiguration('imu_port'),

                # 点云配置
                'fixed_points_count': LaunchConfiguration('fixed_points_count'),
                'remove_invalid_points': LaunchConfiguration('remove_invalid_points'),
                'organize_cloud': LaunchConfiguration('organize_cloud'),

                # 设备与坐标系
                'lidar_type': LaunchConfiguration('lidar_type'),
                'host_ip': LaunchConfiguration('host_ip'),
                'frame_id': LaunchConfiguration('frame_id'),

                # 角度范围
                'min_angle': LaunchConfiguration('min_angle'),
                'max_angle': LaunchConfiguration('max_angle'),

                # 时间与IMU
                'use_gps_clock': LaunchConfiguration('use_gps_clock'),
                'use_tail_time': LaunchConfiguration('use_tail_time'),
                'use_imu_data': LaunchConfiguration('use_imu_data'),

                # Scan输出
                'publish_scan_topic': LaunchConfiguration('publish_scan_topic'),
                'scan_topic_name': LaunchConfiguration('scan_topic_name'),
                'scan_choosed_ring': LaunchConfiguration('scan_choosed_ring'),
                'scan_resolution': LaunchConfiguration('scan_resolution'),

                # 去噪
                'denoise_enable': LaunchConfiguration('denoise_enable'),
                #'denoise_line': LaunchConfiguration('denoise_line'),
                'denoise_threshold': LaunchConfiguration('denoise_threshold'),

                # 调试
                'debug_mode': LaunchConfiguration('debug_mode'),
                'log_path': LaunchConfiguration('log_path'),
            }]
        )
    ])

