"""Exercise the installed D1 Max plugin and its ROS interfaces on loopback."""

import argparse
import os
import signal
import socket
import subprocess
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def wait_for(node, condition):
    """Wait for a ROS response or a match."""
    deadline = time.monotonic() + 8
    while not condition():
        assert time.monotonic() < deadline, 'Timed out waiting for D1 Max'
        rclpy.spin_once(node, timeout_sec=0.05)


def call(node, service, name, request):
    """Call a private service on the bridge."""
    client = node.create_client(service, '/nav_bridge_node/' + name)
    try:
        assert client.wait_for_service(timeout_sec=8), name
        future = client.call_async(request)
        wait_for(node, future.done)
        return future.result()
    finally:
        node.destroy_client(client)


def set_parameter_service(node, service, name, value):
    """Call a parameter-based operation using its legacy argument name."""
    request = SetParameters.Request(parameters=[Parameter(
        name=name,
        value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value),
    )])
    return call(node, SetParameters, service, request).results[0]


def check_bridge(node, executable, params_file, port, source):
    """Check both IMU sources and the D1-specific services and state topics."""
    args = [
        executable, '--ros-args', '--params-file', params_file,
        '-p', 'd1_host_ip:=127.0.0.1', '-p', f'd1_host_port:={port}',
        '-p', 'auto_reconnect:=false', '-p', 'connect_timeout_ms:=150',
        '-p', f'imu_source:={source}', '-p', 'imu_driver_topic:=/fixture_imu',
        '-p', 'charge_task_confirmation_timeout_sec:=2',
        '-p', 'charge_pile_connection_timeout_sec:=3',
    ]
    with subprocess.Popen(args) as bridge:
        try:
            samples = []
            subscription = node.create_subscription(
                Imu, '/imu/data', samples.append, qos_profile_sensor_data
            )
            publisher = node.create_publisher(Imu, '/fixture_imu', qos_profile_sensor_data)
            try:
                wait_for(node, lambda: subscription.get_publisher_count() == 1)
                queried = set_parameter_service(node, 'charge_command', 'charge_command', 'query')
                assert queried.successful and queried.reason.startswith('D1 charge state=')
                if source == 'imu_driver':
                    wait_for(node, lambda: publisher.get_subscription_count() == 1)
                    msg = Imu()
                    msg.header.frame_id = 'original_frame'
                    msg.header.stamp.sec = 123
                    msg.orientation_covariance[0] = -1.0
                    msg.angular_velocity.z = 0.25

                    def relayed():
                        publisher.publish(msg)
                        return samples

                    wait_for(node, relayed)
                    assert samples[-1] == msg
                else:
                    assert publisher.get_subscription_count() == 0

                topics = dict(node.get_publisher_names_and_types_by_node('nav_bridge_node', '/'))
                assert {
                    '/robot_body_height_state', '/charge_manager_state',
                    '/leg_odom', '/joint_states',
                } <= topics.keys()
                assert not set_parameter_service(node, 'set_gait', 'gait', 'unknown').successful
                unsupported = set_parameter_service(
                    node, 'set_body_height', 'body_height', 'unsupported'
                )
                assert not unsupported.successful and 'not supported' in unsupported.reason
                timeouts = call(node, GetParameters, 'get_parameters', GetParameters.Request(
                    names=[
                        'charge_task_confirmation_timeout_sec',
                        'charge_pile_connection_timeout_sec',
                    ]
                ))
                assert [value.integer_value for value in timeouts.values] == [2, 3]
            finally:
                node.destroy_subscription(subscription)
                node.destroy_publisher(publisher)
        finally:
            if bridge.poll() is None:
                bridge.send_signal(signal.SIGINT)
            try:
                bridge.wait(timeout=5)
            except subprocess.TimeoutExpired:
                bridge.kill()
                bridge.wait()
                raise
        assert bridge.returncode == 0
    wait_for(node, lambda: ('nav_bridge_node', '/') not in node.get_node_names_and_namespaces())


def main():
    """Run against a reserved local UDP port with no robot attached."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--executable', required=True)
    parser.add_argument('--params-file', required=True)
    args = parser.parse_args()
    os.environ['ROS_DOMAIN_ID'] = '177'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    node = rclpy.create_node('d1_max_plugin_test')
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as endpoint:
            endpoint.bind(('127.0.0.1', 0))
            port = endpoint.getsockname()[1]
            for source in ('imu_driver', 'sdk'):
                check_bridge(node, args.executable, args.params_file, port, source)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
