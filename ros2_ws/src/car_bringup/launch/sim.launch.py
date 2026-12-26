"""仿真用: 只启动底盘驱动(连虚拟串口)和 TF, 不启动真实雷达。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument as SafetyArg
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Cfg, PythonExpression
from launch_ros.actions import Node


def safety_nodes():
    """cmd_vel -> collision_monitor -> cmd_vel_safe -> base_driver; 默认关闭, safety:=true 开启(实验性)。"""
    cfg = os.path.join(get_package_share_directory('car_bringup'), 'config', 'collision_monitor.yaml')
    on = IfCondition(Cfg('safety'))
    return [
        SafetyArg('safety', default_value='false'),
        SafetyArg('yield', default_value='false'),
        Node(package='car_bringup', executable='yield_node.py', output='screen',
             condition=IfCondition(Cfg('yield'))),
        Node(package='nav2_collision_monitor', executable='collision_monitor', output='screen',
             parameters=[cfg], condition=on),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_safety', condition=on,
             parameters=[{'autostart': True, 'node_names': ['collision_monitor']}]),
    ]


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('car_description'), 'urdf', 'car.urdf.xacro')
    with open(urdf) as f:
        description = f.read()
    return LaunchDescription(safety_nodes() + [
        Node(package='car_bringup', executable='base_driver', output='screen',
             remappings=[('cmd_vel', PythonExpression(
                 ["'cmd_vel_safe' if 'true' in ('", Cfg('safety'), "', '", Cfg('yield'), "') else 'cmd_vel'"]))],
             parameters=[{'port': '/tmp/car'}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
    ])
