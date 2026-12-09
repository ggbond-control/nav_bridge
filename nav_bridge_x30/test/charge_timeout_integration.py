#!/usr/bin/env python3
"""Run the real X30 node against loopback UDP; never connects to hardware."""
import argparse
from functools import partial
import math
import os
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rviz_2d_overlay_msgs.msg import OverlayText
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32, UInt8
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


def verify_ros_interfaces(node, udp, motion_port, packets, result):
    """Check the ROS interfaces driven by simulated motion-host datagrams."""
    observed = {}
    topics = {
        '/robot_basic_state': Int32,
        '/robot_gait_state': Int32,
        '/robot_body_height_state': Int32,
        '/imu/data': Imu,
        '/leg_odom': Odometry,
        '/tf': TFMessage,
        '/battery/level': UInt8,
        '/battery_text': OverlayText,
    }

    def record(topic, message):
        observed.setdefault(topic, message)

    subscriptions = [
        node.create_subscription(message_type, topic, partial(record, topic), 10)
        for topic, message_type in topics.items()
    ]
    deadline = time.monotonic() + 4
    while not all(sub.get_publisher_count() for sub in subscriptions):
        assert time.monotonic() < deadline, 'Timed out discovering X30 publishers'
        rclpy.spin_once(node, timeout_sec=0.04)

    def send(code, payload):
        udp.sendto(
            struct.pack('<III', code, len(payload), 1) + payload, ('127.0.0.1', motion_port)
        )

    deadline = time.monotonic() + 4
    while len(observed) < len(topics) and time.monotonic() < deadline:
        send(0x1009, struct.pack('<BB2x9f2I10s2x', 16, 33, 0, 0, 1.5, -2, 0.5,
                                 0.25, 0.5, -0.125, 0, 0, 0, b''))
        send(0x100A, struct.pack('<i9f144x', 0, 0, 0, 90, 1, 2, 3, 4, 5, 6))
        send(0x21050F0A, struct.pack('<19xB19x', 73))
        udp.sendto(struct.pack('<III', 0x11050F08, 0, 0), ('127.0.0.1', motion_port))
        rclpy.spin_once(node, timeout_sec=0.04)

    assert observed.keys() == topics.keys(), f'Missing topics: {topics.keys() - observed.keys()}'
    assert observed['/robot_basic_state'].data == 16
    assert observed['/robot_gait_state'].data == 33
    assert observed['/robot_body_height_state'].data == 0
    assert observed['/battery/level'].data == 73
    assert observed['/battery_text'].text == '电量：73%'
    imu = observed['/imu/data']
    assert imu.header.frame_id == 'x30_imu'
    assert imu.angular_velocity.z == 3 and imu.linear_acceleration.x == 4
    assert math.isclose(imu.orientation.z, math.sqrt(0.5))
    odom = observed['/leg_odom']
    tf = observed['/tf'].transforms[0]
    assert odom.header.frame_id == tf.header.frame_id == 'x30_odom'
    assert odom.child_frame_id == tf.child_frame_id == 'x30_base'
    assert odom.header.stamp == tf.header.stamp
    assert odom.pose.pose.position.x == tf.transform.translation.x == 1.5
    assert odom.pose.pose.orientation == tf.transform.rotation
    assert odom.twist.twist.angular.z == -0.125

    def trigger(service):
        client = node.create_client(Trigger, f'/nav_bridge_node/{service}')
        assert client.wait_for_service(timeout_sec=2)
        return client.call_async(Trigger.Request())

    def trigger_result(reply):
        rclpy.spin_until_future_complete(node, reply, timeout_sec=2)
        assert reply.done() and reply.result().success
        return reply.result().message

    for service in ('stand', 'ready'):
        assert 'standing in RL mode with MOUNTAIN gait' in trigger_result(trigger(service))

    for service, parameter, value in (
        ('set_gait', 'gait', 'mountain'),
        ('set_body_height', 'body_height', 'normal'),
    ):
        client = node.create_client(SetParameters, f'/nav_bridge_node/{service}')
        assert client.wait_for_service(timeout_sec=2)
        request = SetParameters.Request(
            parameters=[
                Parameter(name=parameter, value=ParameterValue(type=4, string_value=value))
            ]
        )
        response = result(client.call_async(request))
        assert response.successful, response.reason
        assert 'already' in response.reason, response.reason

    velocity = node.create_publisher(Twist, '/cmd_vel', 10)
    cmd = Twist()
    cmd.linear.x = 0.4
    start = len(packets)
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        velocity.publish(cmd)
        if any(code == 0x21010130 and value > 0 for code, value, _ in packets[start:]):
            break
        time.sleep(0.025)
    else:
        raise AssertionError('No forward axis packet from /cmd_vel')
    assert any(code == 0x21040001 for code, _, _ in packets[start:])
    cutoff = len(packets)
    deadline = time.monotonic() + 0.8
    while time.monotonic() < deadline:
        if any(code == 0x21010130 and value == 0 for code, value, _ in packets[cutoff:]):
            break
        time.sleep(0.02)
    else:
        raise AssertionError('Velocity did not return to zero on timeout')
    assert trigger_result(trigger('release_control')) == 'Control released and heartbeat stopped.'

    cutoff = len(packets)
    reply = trigger('lie')
    deadline = time.monotonic() + 1.5
    while not any(code == 0x21010202 for code, _, _ in packets[cutoff:]):
        assert time.monotonic() < deadline, 'Lie did not send the stand/lie toggle'
        time.sleep(0.02)
    send(0x1009, struct.pack('<60x'))
    assert trigger_result(reply) == 'Robot has lied down.'

    cutoff = len(packets)
    assert trigger_result(trigger('soft_estop')) == 'Soft estop command sent.'
    deadline = time.monotonic() + 1
    while not any(code == 0x21010C0E for code, _, _ in packets[cutoff:]):
        assert time.monotonic() < deadline, 'Missing soft-estop command'
        time.sleep(0.02)


def main():
    os.environ['ROS_DOMAIN_ID'] = '216'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

    parser = argparse.ArgumentParser()
    parser.add_argument('--executable', required=True)
    parser.add_argument('--params-file', required=True)
    args = parser.parse_args()
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', 0))
    udp.settimeout(0.1)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as local:
        local.bind(('127.0.0.1', 0))
        motion_port = local.getsockname()[1]
    state = None
    packets = []
    stopping = threading.Event()

    def respond():
        while not stopping.is_set():
            try:
                data, peer = udp.recvfrom(4096)
            except socket.timeout:
                continue
            code, value, kind = struct.unpack('<III', data[:12])
            packets.append((code, value, time.monotonic()))
            if state is not None and code in (0x91910250, 0x91910253):
                udp.sendto(struct.pack('<III', code, state, 0), peer)

    thread = threading.Thread(target=respond)
    thread.start()
    rclpy.init()
    node = rclpy.create_node('x30_charge_timeout_test')
    charge = node.create_client(SetParameters, '/nav_bridge_node/charge_command')
    parameters = node.create_client(GetParameters, '/nav_bridge_node/get_parameters')
    charge_states = []
    node.create_subscription(
        Int32, '/charge_manager_state', lambda message: charge_states.append(message.data), 10
    )
    process = None
    with tempfile.TemporaryFile(mode='w+') as log:
        try:
            process = subprocess.Popen(
                [
                    args.executable,
                    '--ros-args',
                    '--params-file',
                    args.params_file,
                    '-p',
                    'motion_host_ip:=127.0.0.1',
                    '-p',
                    f'motion_host_port:={udp.getsockname()[1]}',
                    '-p',
                    f'local_recv_port:={motion_port}',
                    '-p',
                    'charge_host_ip:=127.0.0.1',
                    '-p',
                    f'charge_host_port:={udp.getsockname()[1]}',
                    '-p',
                    'charge_local_port:=0',
                    '-p',
                    f'charge_config_port:={udp.getsockname()[1]}',
                    '-p',
                    'enable_charge_state_query:=false',
                    '-p',
                    'startup_acquire_control:=false',
                    '-p',
                    'charge_command_timeout_ms:=800',
                    '-p',
                    'cmd_vel_timeout_ms:=250',
                    '-p',
                    'publish_tf:=true',
                    '-p',
                    'imu_frame_id:=x30_imu',
                    '-p',
                    'odom_frame_id:=x30_odom',
                    '-p',
                    'base_frame_id:=x30_base',
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            assert charge.wait_for_service(timeout_sec=10), 'X30 charge service missing'

            def request(command):
                return charge.call_async(
                    SetParameters.Request(
                        parameters=[
                            Parameter(
                                name='charge_command',
                                value=ParameterValue(type=2, integer_value=command),
                            )
                        ]
                    )
                )

            def result(future, timeout=2):
                rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
                assert future.done(), 'Request did not finish within its bound'
                return future.result().results[0]

            verify_ros_interfaces(node, udp, motion_port, packets, result)

            # No UDP response: the charge worker waits, ROS services still run.
            pending = request(4)
            health = parameters.call_async(
                GetParameters.Request(names=['charge_command_timeout_ms'])
            )
            rclpy.spin_until_future_complete(node, health, timeout_sec=0.4)
            assert health.done(), 'Charge wait blocked ROS callbacks'
            failed = result(pending)
            assert not failed.successful and 'Timed out' in failed.reason

            # Reproduce the field status: unknown 0x100B is not success and cannot hang.
            state = 0x100B
            failed = result(request(4))
            assert not failed.successful and '4107' in failed.reason, failed.reason
            assert 0x100B in charge_states

            # A queued QUERY cannot overtake STOP and falsely prove its completion.
            before = len(packets)
            pending = request(4)
            time.sleep(0.15)  # QUERY has its own later deadline while still joining the queue.
            barrier = request(3)
            failed = result(pending)
            assert not failed.successful
            assert result(barrier).successful
            charge_packets = [p for p in packets[before:] if p[0] in (0x91910250, 0x91910253)]
            assert charge_packets[0][:2] == (0x91910250, 0)
            assert charge_packets[-1][0] == 0x91910253
            assert charge_packets[-1][2] - charge_packets[0][2] >= 0.6

            # Firmware recovery permits the next command without restarting either node.
            state = 0
            assert result(request(4)).successful
            assert result(request(3)).successful
            assert result(
                charge.call_async(
                    SetParameters.Request(parameters=[
                        Parameter(name='charge_command',
                                  value=ParameterValue(type=4, string_value='qUeRy')),
                    ])
                )
            ).successful

            # Bound admission as well as execution, including the time spent in queue.
            state = None
            # The bridge queues four requests and executes one. Keep the burst
            # within the ROS service QoS depth of ten to test bridge admission.
            futures = [request(4) for _ in range(8)]
            outcomes = [result(future) for future in futures]
            assert all(not item.successful for item in outcomes)
            assert any('queue is full' in item.reason for item in outcomes)
            state = 0
            assert result(request(4)).successful
            print(
                'X30: ROS telemetry, TF, velocity, control release, charge deadline, '
                'unknown status, responsiveness, serial barrier, queue bound and retry passed'
            )
        except BaseException:
            log.seek(0)
            print(log.read())
            raise
        finally:
            if process is not None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()
            stopping.set()
            thread.join(timeout=2)
            udp.close()


if __name__ == '__main__':
    main()
