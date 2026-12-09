"""Exercise the generic node against a plugin discovered through the ament index."""

import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger


def wait_until(node, predicate):
    """Spin until the expected graph or message is observed."""
    deadline = time.monotonic() + 8
    while not predicate():
        if time.monotonic() >= deadline:
            raise AssertionError('Timed out waiting for ROS graph or message')
        rclpy.spin_once(node, timeout_sec=0.05)


def call(node, service_type, name, request):
    """Call a private service on the bridge node."""
    client = node.create_client(service_type, '/core_mock/' + name)
    assert client.wait_for_service(timeout_sec=8), name
    future = client.call_async(request)
    wait_until(node, future.done)
    response = future.result()
    node.destroy_client(client)
    return response


def run_checks(node):
    """Check topic discovery, callback delivery, and service dispatch."""
    topic_names = {
        '/imu/data', '/raw_vel', '/robot_basic_state', '/robot_gait_state',
        '/battery/level', '/robot_fault', '/core_mock/backend_status',
    }

    def publishers():
        if ('core_mock', '/') not in node.get_node_names_and_namespaces():
            return set()
        return {
            name for name, _ in node.get_publisher_names_and_types_by_node('core_mock', '/')
        }

    wait_until(node, lambda: topic_names <= publishers())
    assert not {'/leg_odom', '/joint_states'} & publishers()

    ready = call(node, Trigger, 'ready', Trigger.Request())
    assert ready.success and ready.message == 'configured'
    for service in ('set_gait', 'set_body_height', 'charge_command'):
        response = call(node, SetParameters, service, SetParameters.Request())
        assert len(response.results) == 1
        result = response.results[0]
        assert not result.successful
        assert result.reason == f"Operation '{service}' is unsupported by this backend"

    request = SetParameters.Request(parameters=[Parameter(
        name='speed', value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=3)
    )])
    result = call(node, SetParameters, 'set_speed', request).results[0]
    assert result.successful and result.reason == '3'
    request.parameters[0].value.integer_value = 2**32 + 3
    result = call(node, SetParameters, 'set_speed', request).results[0]
    assert not result.successful and 'out of range' in result.reason

    raw_samples, imu_samples = [], []
    raw_sub = node.create_subscription(Twist, '/raw_vel', raw_samples.append, 10)
    imu_sub = node.create_subscription(
        Imu, '/imu/data', imu_samples.append, qos_profile_sensor_data
    )
    velocity = node.create_publisher(Twist, '/cmd_vel', 1)
    wait_until(node, lambda: velocity.get_subscription_count() and
               raw_sub.get_publisher_count() and imu_sub.get_publisher_count())
    command = Twist()
    command.linear.x = 0.25
    command.linear.y = -0.5
    command.angular.z = 0.75

    def received_samples():
        velocity.publish(command)
        return raw_samples and imu_samples

    wait_until(node, received_samples)
    assert raw_samples[0] == command
    assert imu_samples[0].header.frame_id == 'mock_imu'
    assert imu_samples[0].linear_acceleration.x == command.linear.x


def main():
    """Launch the executable and verify it shuts down on SIGINT."""
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = '176'
    rclpy.init(args=[])
    node = rclpy.create_node('nav_bridge_core_test')
    env = os.environ.copy()
    env['AMENT_PREFIX_PATH'] = os.pathsep.join(
        filter(None, (sys.argv[2], env.get('AMENT_PREFIX_PATH')))
    )
    try:
        with subprocess.Popen([
            sys.argv[1], '--ros-args', '-r', '__node:=core_mock',
            '-p', 'backend_plugin:=nav_bridge_core/MockBackend',
            '-p', 'mock_label:=configured', '-p', 'imu_frame_id:=mock_imu',
        ], env=env) as bridge:
            try:
                run_checks(node)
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
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
