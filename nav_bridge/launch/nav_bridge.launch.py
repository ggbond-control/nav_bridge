"""Unified nav_bridge launch; robot_type is selected in config/nav_bridge.yaml."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_node(context):
    pkg_dir = get_package_share_directory('nav_bridge')
    selector_file = os.path.join(pkg_dir, 'config', 'nav_bridge.yaml')
    with open(selector_file, encoding='utf-8') as stream:
        default_type = yaml.safe_load(stream).get('robot_type', 'x30')
    robot_type = LaunchConfiguration('robot_type').perform(context) or default_type
    robot_type = 'd1_max' if robot_type == 'd1m' else robot_type
    plugins = {
        'tank': 'nav_bridge::TankBackend',
        'r750': 'nav_bridge::R750Backend',
        'cyvet': 'nav_bridge::CyvetBackend',
        'd1_max': 'nav_bridge::D1MaxBackend',
    }
    if robot_type == 'x30':
        package = 'nav_bridge'
        executable = 'x30_nav_bridge_node'
        model_share = pkg_dir
    elif robot_type in plugins:
        model_share = get_package_share_directory(f'nav_bridge_{robot_type}')
        package = 'nav_bridge_core'
        executable = 'nav_bridge_node'
    else:
        raise RuntimeError(f'Unsupported robot_type: {robot_type}')

    params_file = os.path.join(model_share, 'config', f'{robot_type}_params.yaml')
    params_override = LaunchConfiguration('params_file').perform(context)
    if params_override:
        params_file = params_override
    environment = {}
    if robot_type == 'cyvet':
        cyclone_file = LaunchConfiguration('cyclonedds_config').perform(context)
        environment = {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}
        if cyclone_file:
            environment['CYCLONEDDS_URI'] = 'file://' + os.path.abspath(cyclone_file)
        elif not os.environ.get('CYCLONEDDS_URI'):
            cyclone_file = os.path.join(model_share, 'config', 'cyvet_cyclonedds.xml')
            environment['CYCLONEDDS_URI'] = 'file://' + os.path.abspath(cyclone_file)
    parameters = [params_file]
    if robot_type in plugins:
        # Older params_file overrides predate backend_plugin.
        parameters.append({'backend_plugin': plugins[robot_type]})
    nav_bridge_node = Node(
        package=package,
        executable=executable,
        name='nav_bridge_node',
        output='screen',
        parameters=parameters,
        emulate_tty=True,
        additional_env=environment,
    )

    return [nav_bridge_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_type', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('cyclonedds_config', default_value=''),
        OpaqueFunction(function=launch_node),
    ])
