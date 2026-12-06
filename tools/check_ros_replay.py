#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Exercise the documented ROS replay with only public sensors and /clock."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data


def check(bag, output):
    output.mkdir(parents=True, exist_ok=True)
    handles, processes = [], []
    result = dict(domain=os.environ.get('ROS_DOMAIN_ID'), estimates=0, invalid=0,
                  first_stamp=None, last_stamp=None, last_status=None, passed=False)

    def start(name, command):
        log = (output/f'{name}.log').open('w')
        handles.append(log)
        p = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True, stdin=subprocess.DEVNULL)
        processes.append((name, p))
        return p

    rclpy.init(args=[])
    node = Node('replay_validation_observer')

    def estimate(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, *msg.pose.covariance]
        if (msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link'
                or not np.all(np.isfinite(values))):
            result['invalid'] += 1
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if result['last_stamp'] is not None and t <= result['last_stamp']:
            result['invalid'] += 1
        result['first_stamp'] = t if result['first_stamp'] is None else result['first_stamp']
        result['last_stamp'] = t
        result['estimates'] += 1

    def status(msg):
        result['last_status'] = json.loads(msg.data)

    subscriptions = [node.create_subscription(Odometry, '/localization/estimate', estimate, qos_profile_sensor_data),
                     node.create_subscription(String, '/localization/filter_status', status, 10)]
    try:
        start('estimator', ['ros2', 'launch', 'lrs_localization', 'estimator.launch.py'])
        player = start('player', ['ros2', 'bag', 'play', str(bag), '--clock', '100', '--rate', '5',
                                  '--delay', '2', '--disable-keyboard-controls', '--topics',
                                  '/localization/gps', '/localization/vo', '/localization/imu'])
        deadline = time.monotonic()+120
        finished = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if player.poll() is not None:
                finished = finished or time.monotonic()
                if time.monotonic()-finished > 1:
                    break
        d = result['last_status']
        result['player_exit_code'] = player.poll()
        result['passed'] = bool(player.poll() == 0 and result['estimates'] > 1000 and result['invalid'] == 0
                                and d is not None and d['counts']['gps_rejected'] >= 1
                                and d['covariance_min_eigenvalue'] > 0
                                and np.all(np.isfinite(d['state']+d['covariance_diagonal'])))
    finally:
        for name, process in reversed(processes):
            if process.poll() is None:
                if name == 'estimator':
                    process.send_signal(signal.SIGINT)
                else:
                    os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for handle in handles:
            handle.close()
        node.destroy_node()
        rclpy.try_shutdown()
        (output/'replay_check.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path, help='Recorded fault flight, with one GPS outlier')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(check(args.bag.resolve(), args.output.resolve()))
