# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Read-only student callbacks for the three allowed public sensors."""
import json
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from .protocol import parse


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('localization_sensor_monitor')
        self.stats = {}
        self.subs = []
        for kind, typ in [('gps', PoseWithCovarianceStamped), ('vo', Odometry), ('imu', Imu)]:
            self.stats[kind] = dict(count=0, first=None, last=None, invalid=0, nonincreasing=0)
            self.subs.append(self.create_subscription(typ, '/localization/' + kind,
                              lambda msg, k=kind: self.receive(k, msg), qos_profile_sensor_data))
        self.pub = self.create_publisher(String, '/localization/sensor_status', 10)
        self.timer = self.create_timer(5.0, self.report)

    def receive(self, kind, msg):
        stat = self.stats[kind]
        try:
            value = parse(kind, msg)
        except ValueError as exc:
            stat['invalid'] += 1
            if stat['invalid'] <= 3:
                self.get_logger().warning(str(exc))
            return
        if stat['last'] is not None and value.stamp <= stat['last']:
            stat['nonincreasing'] += 1
            return
        if stat['first'] is None:
            stat['first'] = value.stamp
        stat['count'] += 1
        stat['last'] = value.stamp

    def report(self):
        data = {}
        for kind, stat in self.stats.items():
            span = (stat['last'] - stat['first']) * 1e-9 if stat['count'] > 1 else 0
            data[kind] = dict(stat, rate_hz=(stat['count']-1)/span if span else 0)
        message = String()
        message.data = json.dumps(data)
        self.pub.publish(message)
        self.get_logger().info(message.data)


def main(args=None):
    rclpy.init(args=args)
    node = SensorMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
