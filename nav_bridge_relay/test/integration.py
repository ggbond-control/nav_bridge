#!/usr/bin/env python3
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField


SENDER, RELAY = sys.argv[1:3]


def params_file(body):
    handle = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    handle.write(body)
    handle.close()
    return handle.name


def start_process(executable, params):
    return subprocess.Popen(
        [executable, '--ros-args', '--params-file', params],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def imu_message(sequence):
    message = Imu()
    message.header.stamp.sec = 123
    message.header.stamp.nanosec = sequence
    message.header.frame_id = 'imu_frame'
    message.orientation.x = float(sequence)
    message.orientation_covariance = [float(i + sequence) for i in range(9)]
    message.angular_velocity.x = sequence / 10.0
    message.linear_acceleration.z = sequence / 5.0
    return message


def cloud_message(sequence):
    message = PointCloud2()
    message.header.stamp.sec = 456
    message.header.stamp.nanosec = sequence
    message.header.frame_id = 'lidar_frame'
    message.height = 1
    message.width = 2
    message.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1)]
    message.is_bigendian = False
    message.point_step = 4
    message.row_step = 8
    message.data = bytearray(struct.pack('<ff', sequence + 0.25, sequence + 1.5))
    message.is_dense = True
    return message


def read_exact(connection, size):
    result = bytearray()
    while len(result) < size:
        chunk = connection.recv(size - len(result))
        if not chunk:
            raise RuntimeError('TCP connection closed before full frame arrived')
        result.extend(chunk)
    return bytes(result)


def verify_drop_oldest(port):
    connection = socket.create_connection(('127.0.0.1', port), timeout=5)
    connection.settimeout(5)
    values = []
    for _ in range(5):
        header = read_exact(connection, 10)
        if header[:3] != b'NB\x01' or header[4] != 0:
            raise AssertionError('unexpected frame header in disconnected queue check')
        length = struct.unpack('>I', header[6:10])[0]
        message = deserialize_message(read_exact(connection, length), Imu)
        values.append(round(message.orientation.x))
    connection.close()
    if values != [7, 8, 9, 10, 11]:
        raise AssertionError(f'drop-oldest queue produced {values}, expected [7, 8, 9, 10, 11]')


def main():
    port_socket = socket.socket()
    port_socket.bind(('127.0.0.1', 0))
    port = port_socket.getsockname()[1]
    port_socket.close()

    sender_yaml = params_file(f'''cdr_tcp_sender:
  ros__parameters:
    listen_host: 127.0.0.1
    listen_port: {port}
    topic_ids: [0, 1]
    topics.id_0.remote_topic: /relay_test/imu_in
    topics.id_0.msg_type: sensor_msgs/msg/Imu
    topics.id_0.qos: sensor_data
    topics.id_0.max_queue: 5
    topics.id_1.remote_topic: /relay_test/cloud_in
    topics.id_1.msg_type: sensor_msgs/msg/PointCloud2
    topics.id_1.qos: sensor_data
    topics.id_1.max_queue: 1
''')
    relay_yaml = params_file(f'''nav_bridge_relay_node:
  ros__parameters:
    backend_plugin: nav_bridge_relay::CdrTcpInput
    remote_host: 127.0.0.1
    remote_port: {port}
    reconnect_interval_ms: 100
    connect_timeout_ms: 500
    topic_ids: [0, 1]
    topics.id_0.remote_topic: /relay_test/imu_in
    topics.id_0.local_topic: /relay_test/imu_out
    topics.id_0.msg_type: sensor_msgs/msg/Imu
    topics.id_0.qos: sensor_data
    topics.id_0.max_queue: 5
    topics.id_1.remote_topic: /relay_test/cloud_in
    topics.id_1.local_topic: /relay_test/cloud_out
    topics.id_1.msg_type: sensor_msgs/msg/PointCloud2
    topics.id_1.qos: sensor_data
    topics.id_1.max_queue: 1
''')

    sender = relay = None
    rclpy.init()
    node = Node('nav_bridge_relay_integration')
    try:
        sender = start_process(SENDER, sender_yaml)
        imu_publisher = node.create_publisher(Imu, '/relay_test/imu_in', qos_profile_sensor_data)
        cloud_publisher = node.create_publisher(PointCloud2, '/relay_test/cloud_in', qos_profile_sensor_data)
        received_imu = []
        received_cloud = []
        node.create_subscription(Imu, '/relay_test/imu_out', received_imu.append, qos_profile_sensor_data)
        node.create_subscription(
            PointCloud2, '/relay_test/cloud_out', received_cloud.append, qos_profile_sensor_data)

        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not imu_publisher.get_subscription_count():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not imu_publisher.get_subscription_count():
            raise AssertionError('sender did not discover the IMU publisher')
        for sequence in range(12):
            imu_publisher.publish(imu_message(sequence))
            time.sleep(0.05)
        time.sleep(0.5)
        verify_drop_oldest(port)

        relay = start_process(RELAY, relay_yaml)
        time.sleep(0.5)
        expected_imu = imu_message(42)
        expected_cloud = cloud_message(42)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and (not received_imu or not received_cloud):
            imu_publisher.publish(expected_imu)
            cloud_publisher.publish(expected_cloud)
            rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.05)
        if not received_imu or not received_cloud:
            raise AssertionError('IMU or PointCloud2 did not pass through TCP')
        if received_imu[-1] != expected_imu:
            raise AssertionError('IMU fields changed in transit')
        if received_cloud[-1] != expected_cloud:
            raise AssertionError('PointCloud2 fields changed in transit')

        stop_process(relay)
        relay = start_process(RELAY, relay_yaml)
        expected_imu = imu_message(84)
        expected_cloud = cloud_message(84)
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline and (
            not received_imu or received_imu[-1] != expected_imu or
            not received_cloud or received_cloud[-1] != expected_cloud
        ):
            imu_publisher.publish(expected_imu)
            cloud_publisher.publish(expected_cloud)
            rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.05)
        if not received_imu or received_imu[-1] != expected_imu:
            raise AssertionError('relay did not reconnect with the expected IMU message')
        if not received_cloud or received_cloud[-1] != expected_cloud:
            raise AssertionError('relay did not reconnect with the expected PointCloud2 message')
        print('PASS: CDR payloads, drop-oldest queue, and TCP reconnect')
    finally:
        stop_process(relay)
        stop_process(sender)
        node.destroy_node()
        rclpy.shutdown()
        for path in (sender_yaml, relay_yaml):
            try:
                os.unlink(path)
            except FileNotFoundError:
                pass


if __name__ == '__main__':
    main()
