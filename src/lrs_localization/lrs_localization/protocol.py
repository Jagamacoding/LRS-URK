# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
# AI assistance: public sensor validation and measurement extraction.
"""Validate the public sensor contract, without reading any truth or MAVROS pose."""
from dataclasses import dataclass
import math
import numpy as np


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def yaw_of(q):
    values = np.array([q.x, q.y, q.z, q.w], dtype=float)
    if not np.all(np.isfinite(values)) or abs(values @ values - 1) > 0.02:
        raise ValueError('invalid orientation quaternion')
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


@dataclass
class Measurement:
    kind: str
    stamp: int
    value: np.ndarray
    covariance: np.ndarray


def parse(kind, msg):
    expected = {'gps': 'map', 'vo': 'vo_odom', 'imu': 'base_link'}[kind]
    if msg.header.frame_id != expected:
        raise ValueError(f'{kind}: expected {expected}, got {msg.header.frame_id}')
    if kind == 'gps':
        p = msg.pose.pose.position
        value = np.array([p.x, p.y, p.z])  # GPS orientation is deliberately not read.
        covariance = np.array(msg.pose.covariance).reshape(6, 6)[:3, :3].copy()
    elif kind == 'vo':
        if msg.child_frame_id != 'base_link':
            raise ValueError('VO twist must be in base_link')
        v = msg.twist.twist.linear
        value = np.array([v.x, v.y, v.z, yaw_of(msg.pose.pose.orientation)])
        covariance = np.zeros((4, 4))
        covariance[:3, :3] = np.array(msg.twist.covariance).reshape(6, 6)[:3, :3]
        covariance[3, 3] = msg.pose.covariance[35]
    else:
        value = np.array([msg.angular_velocity.z])
        covariance = np.array([[msg.angular_velocity_covariance[8]]])
    if not np.all(np.isfinite(value)) or not np.all(np.isfinite(covariance)):
        raise ValueError(f'{kind}: nonfinite value/covariance')
    if np.any(np.diag(covariance) <= 0):
        raise ValueError(f'{kind}: covariance diagonal must be positive')
    covariance = (covariance + covariance.T) * 0.5
    if np.linalg.eigvalsh(covariance).min() <= 0:
        raise ValueError(f'{kind}: covariance must be positive definite')
    return Measurement(kind, stamp_ns(msg), value, covariance)
