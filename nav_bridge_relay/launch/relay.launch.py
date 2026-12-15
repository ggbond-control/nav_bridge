from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    default_params = PathJoinSubstitution([
        FindPackageShare('nav_bridge_relay'), 'config', 'd1m_relay.yaml'
    ])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='nav_bridge_relay',
            executable='nav_bridge_relay_node',
            name='nav_bridge_relay_node',
            output='screen',
            parameters=[params_file],
        ),
    ])
