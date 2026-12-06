# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
import math
import pytest
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from lrs_localization.protocol import parse, wrap


def test_gps_orientation_is_not_an_observation():
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    for i in [0, 7, 14]:
        msg.pose.covariance[i] = 0.36
    msg.pose.pose.orientation.w = float('nan')
    assert parse('gps', msg).value.shape == (3,)


def test_vo_rejects_twist_in_wrong_frame():
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'vo_odom', 'map'
    with pytest.raises(ValueError, match='base_link'):
        parse('vo', msg)


def test_invalid_imu_does_not_enter_filter():
    msg = Imu()
    msg.header.frame_id = 'base_link'
    msg.angular_velocity_covariance[8] = 0.000016
    msg.angular_velocity.z = float('nan')
    with pytest.raises(ValueError, match='nonfinite'):
        parse('imu', msg)


def test_wrap_crosses_pi_without_full_turn():
    assert abs(wrap(math.radians(-179)-math.radians(179)) - math.radians(2)) < 1e-12
