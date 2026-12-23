import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('car_description'), 'urdf', 'car.urdf.xacro')
    with open(urdf) as f:  # 文件内没有 xacro 宏, 可直接读取
        description = f.read()
    return LaunchDescription([
        # RPLIDAR A1: 115200; C1: 460800
        DeclareLaunchArgument('lidar_baud', default_value='115200'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/car_rplidar'),
        Node(package='car_bringup', executable='base_driver', output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='rplidar_ros', executable='rplidar_composition', output='screen',
             parameters=[{
                 'serial_port': LaunchConfiguration('lidar_port'),
                 'serial_baudrate': ParameterValue(LaunchConfiguration('lidar_baud'), value_type=int),
                 'frame_id': 'laser_link',
                 'angle_compensate': True,
             }]),
    ])
