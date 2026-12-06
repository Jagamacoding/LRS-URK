# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
# AI assistance: ROS adapter and asynchronous fusion integration.
"""Live ROS adapter. Its only measurement subscriptions are the three public sensors."""
import json
import math
from dataclasses import fields
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from .filter import Fusion, Settings
from .protocol import parse


class Estimator(Node):
    def __init__(self):
        super().__init__('localization_estimator')
        defaults = Settings()
        values = {f.name: self.declare_parameter(f.name, getattr(defaults, f.name)).value
                  for f in fields(Settings)}
        self.fusion = Fusion(Settings(**values))
        self.output = self.create_publisher(Odometry, '/localization/estimate', 10)
        self.diagnostic = self.create_publisher(String, '/localization/filter_status', 10)
        self.subscriptions_kept = [self.create_subscription(typ, '/localization/'+kind,
                                   lambda msg, k=kind: self.receive(k, msg), qos_profile_sensor_data)
                                   for kind, typ in [('gps', PoseWithCovarianceStamped),
                                                     ('vo', Odometry), ('imu', Imu)]]
        self.failed = False
        self.invalid = dict(gps=0, vo=0, imu=0)
        self.last_publish, self.last_diagnostic = -1, -1
        self.availability = {}
        self.rejection_count = 0
        self.initialized = False
        self.get_logger().info('Own ENU eight-state EKF; waiting for GPS average, VO yaw and gyro')

    def receive(self, kind, message):
        if self.failed:
            return
        try:
            measurement = parse(kind, message)
        except ValueError as exc:
            self.invalid[kind] += 1
            if self.invalid[kind] == 1 or self.invalid[kind] % 100 == 0:
                self.get_logger().warning(str(exc))
            return
        try:
            outputs = self.fusion.add(measurement)
        except (ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
            self.failed = True
            self.get_logger().fatal(f'Estimation stopped: {exc}; controller must land on stale estimate')
            return
        f = self.fusion
        if not outputs:
            return
        if not self.initialized:
            self.initialized = True
            self.get_logger().info(f'Initialized from {len(f.initial_gps)} GPS samples; position={f.filter.x[:3]}')
        if f.counts['gps_rejected'] > self.rejection_count:
            self.rejection_count = f.counts['gps_rejected']
            self.get_logger().warning(f'GPS rejected: NIS={f.last_nis["gps"]:.3f} > gate={f.settings.gps_gate:.3f}')
        stamp, x, P = outputs[-1]
        if stamp-self.last_publish >= 20_000_000:
            self.publish(stamp, x, P)
            self.last_publish = stamp
        if stamp-self.last_diagnostic >= 1_000_000_000:
            self.status(stamp, x, P)
            self.last_diagnostic = stamp

    def publish(self, stamp, x, P):
        msg = Odometry()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        msg.header.frame_id, msg.child_frame_id = 'map', 'base_link'
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = map(float, x[:3])
        q.z, q.w = math.sin(x[6]/2), math.cos(x[6]/2)
        # Pose order [xyz, roll, pitch, yaw]; roll/pitch are not estimated.
        pose_cov = np.zeros((6, 6))
        pose_cov[3, 3] = pose_cov[4, 4] = 1e6
        indices = [0, 1, 2, 6]
        pose_cov[np.ix_([0, 1, 2, 5], [0, 1, 2, 5])] = P[np.ix_(indices, indices)]
        msg.pose.covariance = pose_cov.ravel().tolist()
        h, H = self.fusion.filter.vo_model(x)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = map(float, h[:3])
        msg.twist.twist.angular.z = float(self.fusion.gyro-x[7])
        J = np.zeros((6, 8))
        J[:3] = H[:3]
        J[5, 7] = -1
        twist_cov = J @ P @ J.T
        twist_cov[3, 3] = twist_cov[4, 4] = 1e6
        twist_cov[5, 5] += self.fusion.gyro_variance
        msg.twist.covariance = twist_cov.ravel().tolist()
        self.output.publish(msg)

    def status(self, stamp, x, P):
        f = self.fusion
        ages = {kind: (stamp-f.last_sensor.get(kind, 0))*1e-9 for kind in ['gps', 'vo', 'imu']}
        for kind, limit in [('gps', .7), ('vo', .3), ('imu', .15)]:
            available = ages[kind] <= limit
            if self.availability.get(kind) != available:
                self.get_logger().info(f'{kind}: {"recovered/active" if available else "timeout; predicting without updates"}')
                self.availability[kind] = available
        data = dict(stamp=stamp, state=x.tolist(), covariance_diagonal=np.diag(P).tolist(),
                    covariance_min_eigenvalue=float(np.linalg.eigvalsh(P).min()),
                    sensor_age_seconds=ages, counts=f.counts, nis=f.last_nis, invalid=self.invalid)
        self.diagnostic.publish(String(data=json.dumps(data)))


def main(args=None):
    rclpy.init(args=args)
    node = Estimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
