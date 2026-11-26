#!/usr/bin/env python3
"""Sensor-only private receiver. No vendor TF, odometry or actuator interfaces."""
import json
import math
import os
import socket
import struct
import threading
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, Imu
from std_msgs.msg import String
from terrain_math import stamp_ns, cloud_xyz


def assert_private():
    if (os.environ.get('ROS_DOMAIN_ID') != '102'
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'):
        raise RuntimeError('Terrain preview requires domain102, localhost=1 and FastDDS')


class Sink(Node):
    def __init__(self):
        assert_private()
        super().__init__('terrain_sensor_sink')
        path = self.declare_parameter('socket', '').value
        stop_file = self.declare_parameter('stop_file', '').value
        self.stop_file = Path(stop_file) if stop_file else None
        self.stream_ended = False
        if not path or len(path.encode()) >= 108:
            raise ValueError('Invalid Unix socket path')
        self.fault = None
        self.last = {}
        self.last_arrival = time.monotonic()
        self.counts = {2:0, 3:0}
        self.types = {2:PointCloud2, 3:Imu}
        self.pubs = {2:self.create_publisher(PointCloud2, '/front_lidar', qos_profile_sensor_data),
                     3:self.create_publisher(Imu, '/front_lidar/imu', QoSProfile(depth=400,reliability=ReliabilityPolicy.RELIABLE))}
        self.status = self.create_publisher(String, '/terrain/sensor_status', 10)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(path)
        os.chmod(path, 0o600)
        self.server.listen(1)
        self.server.settimeout(10.)
        self.create_timer(.5, self.report)
        self.conn = None
        self.worker = threading.Thread(target=self.receive, daemon=True)
        self.worker.start()

    def fail(self, reason):
        if self.fault is None:
            self.fault = str(reason)
            self.get_logger().error('Latched sensor FAULT: ' + self.fault)

    def report(self):
        if self.fault is None and not self.stream_ended and time.monotonic() - self.last_arrival > 12:
            self.fail('No valid sensor input within startup timeout')
        self.status.publish(String(data=json.dumps({'state':'FAULT' if self.fault else 'ENDED_PREVIEW' if self.stream_ended else 'PREVIEW_ONLY',
                            'counts':self.counts, 'fault':self.fault, 'actuator_connected':False})))
        if self.fault is not None:
            raise RuntimeError('Sensor session failed: ' + self.fault)

    def accept(self, index, message):
        if self.fault is not None:
            return
        stamp = stamp_ns(message.header.stamp)
        now = self.get_clock().now().nanoseconds
        if now - stamp > 1_000_000_000 or stamp - now > 100_000_000:
            raise ValueError('Sensor timestamp stale or in the future')
        if stamp <= self.last.get(index, -1):
            raise ValueError('Sensor timestamp repeated or moved backwards')
        if index == 2:
            if message.header.frame_id != 'livox_frame':
                raise ValueError('Unexpected raw LiDAR frame')
            cloud_xyz(message, raw_livox=True)
        elif index == 3:
            if message.header.frame_id != 'livox_frame':
                raise ValueError('Unexpected raw IMU frame; audit mounting before use')
            vals = [message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z,
                    message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z]
            if not all(math.isfinite(v) for v in vals):
                raise ValueError('Invalid IMU values')
        else:
            raise ValueError('Input message outside sensor-only allowlist')
        self.last[index] = stamp
        self.last_arrival = time.monotonic()
        self.pubs[index].publish(message)
        self.counts[index] += 1

    def receive(self):
        try:
            self.conn, _ = self.server.accept()
            self.conn.settimeout(2.)
            def exact(n):
                data = bytearray()
                while len(data) < n:
                    part = self.conn.recv(n-len(data))
                    if not part:
                        raise EOFError('Sensor source disconnected')
                    data.extend(part)
                return bytes(data)
            while rclpy.ok() and self.fault is None:
                index, size = struct.unpack('!BI', exact(5))
                if index not in self.types or not 0 < size <= 16*1024*1024:
                    raise ValueError('Invalid sensor-only socket frame')
                self.accept(index, deserialize_message(exact(size), self.types[index]))
        except Exception as error:
            if rclpy.ok():
                if (isinstance(error,(EOFError,OSError)) and self.fault is None
                        and self.stop_file is not None and self.stop_file.is_file()):
                    self.stream_ended = True
                else:
                    self.fail(error)
        finally:
            if self.conn:
                self.conn.close()
            self.server.close()


def main():
    rclpy.init()
    node = Sink()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
