"""Launch the backend selected in config/nav_bridge.yaml or by robot_type."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_node(context):
    """Resolve the selected model's installed configuration and launch the core node."""
    pkg_dir = get_package_share_directory('nav_bridge')
    selector_file = os.path.join(pkg_dir, 'config', 'nav_bridge.yaml')
    with open(selector_file, encoding='utf-8') as stream:
        default_type = yaml.safe_load(stream).get('robot_type', 'x30')
    robot_type = LaunchConfiguration('robot_type').perform(context) or default_type
    robot_type = 'd1_max' if robot_type == 'd1m' else robot_type
    model_share = get_package_share_directory(f'nav_bridge_{robot_type}')

    default_params = os.path.join(model_share, 'config', f'{robot_type}_params.yaml')
    with open(default_params, encoding='utf-8') as stream:
        plugin = yaml.safe_load(stream)['nav_bridge_node']['ros__parameters']['backend_plugin']
    params_override = LaunchConfiguration('params_file').perform(context)
    params_file = params_override or default_params
    environment = {}
    if robot_type == 'cyvet':
        cyclone_file = LaunchConfiguration('cyclonedds_config').perform(context)
        environment = {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}
        if cyclone_file:
            environment['CYCLONEDDS_URI'] = 'file://' + os.path.abspath(cyclone_file)
        elif not os.environ.get('CYCLONEDDS_URI'):
            cyclone_file = os.path.join(model_share, 'config', 'cyvet_cyclonedds.xml')
            environment['CYCLONEDDS_URI'] = 'file://' + os.path.abspath(cyclone_file)
    # Older params_file overrides predate backend_plugin.
    parameters = [params_file, {'backend_plugin': plugin}]
    nav_bridge_node = Node(
        package='nav_bridge_core',
        executable='nav_bridge_node',
        name='nav_bridge_node',
        output='screen',
        parameters=parameters,
        emulate_tty=True,
        additional_env=environment,
    )

    return [nav_bridge_node]


def generate_launch_description():
    """Declare the model, parameter file, and Cyvet DDS overrides."""
    return LaunchDescription([
        DeclareLaunchArgument('robot_type', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('cyclonedds_config', default_value=''),
        OpaqueFunction(function=launch_node),
    ])
