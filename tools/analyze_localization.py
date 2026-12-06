#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Offline evaluation only: truth never goes back to the estimator/controller."""
import argparse
import json
import math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def stats(values):
    values = np.asarray(values)
    return dict(mean=np.mean(values, axis=0).tolist(), std=np.std(values, axis=0, ddof=1).tolist(),
                rms=np.sqrt(np.mean(values**2, axis=0)).tolist(), maximum_abs=np.max(np.abs(values), axis=0).tolist())


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    wanted = {'/localization/gps': 'gps', '/localization/vo': 'vo', '/localization/imu': 'imu',
              '/evaluation/ground_truth': 'truth', '/localization/estimate': 'estimate'}
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in wanted}
    data = {kind: [] for kind in wanted.values()}
    while reader.has_next():
        name, raw, _ = reader.read_next()
        if name not in types:
            continue
        msg = deserialize_message(raw, types[name])
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        kind = wanted[name]
        if kind == 'imu':
            row = [t, msg.angular_velocity.z]
        else:
            p = msg.pose.pose.position
            row = [t, p.x, p.y, p.z]
            if kind != 'gps':
                row += [yaw(msg.pose.pose.orientation)]
            if kind == 'truth':
                row += [msg.twist.twist.angular.z]
        data[kind].append(row)
    for kind, rows in data.items():
        if rows:
            rows = np.array(sorted(rows))
            _, indices = np.unique(rows[:, 0], return_index=True)
            data[kind] = rows[indices]
        else:
            data[kind] = np.empty((0, 1))
    return data


def analyze(run):
    manifest = json.loads((run/'manifest.json').read_text())
    data = read_bag(run/'bag')
    truth = data['truth']
    if len(truth) < 10:
        raise RuntimeError('No evaluation truth in recorded bag')
    report = dict(seed=manifest['seed'], scenario=manifest['scenario'], rates={}, frames='Public map / vo_odom / base_link contract checked by sensor_monitor')
    for name in ['gps', 'vo', 'imu']:
        rows = data[name]
        report['rates'][name] = dict(count=len(rows), hz=(len(rows)-1)/(rows[-1, 0]-rows[0, 0]))
    interp = lambda ts, columns: np.column_stack([np.interp(ts, truth[:, 0], truth[:, c]) for c in columns])
    gps, vo, imu = data['gps'], data['vo'], data['imu']
    gps_error = gps[:, 1:4]-interp(gps[:, 0], [1, 2, 3])
    vo_error = vo[:, 1:4]-interp(vo[:, 0], [1, 2, 3])
    vo_drift = vo_error-vo_error[0]
    takeoffs = [e['sim_time'] for e in manifest['events'] if e['phase'] == 'TAKEOFF']
    stationary_end = takeoffs[0] if takeoffs else imu[-1, 0]
    stationary = (imu[:, 0] > max(1.0, imu[0, 0]+0.5)) & (imu[:, 0] < stationary_end)
    gyro_error = imu[:, 1]-interp(imu[:, 0], [5])[:, 0]
    report['gps_position_error_m'] = stats(gps_error)
    report['vo_relative_drift_m'] = dict(final_xyz=vo_drift[-1].tolist(), maximum_norm=float(np.max(np.linalg.norm(vo_drift, axis=1))))
    report['stationary_gyro_bias_rad_s'] = stats(gyro_error[stationary])
    report['stationary_gyro_samples'] = int(stationary.sum())
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    for i, label in enumerate('xyz'):
        axes[0, 0].plot(gps[:, 0], gps_error[:, i], '.', ms=2, label=label)
        axes[0, 1].plot(vo[:, 0], vo_drift[:, i], label=label)
    axes[0, 0].set(title='GPS minus truth', xlabel='Simulation time [s]', ylabel='Error [m]')
    axes[0, 1].set(title='VO drift relative to initial error', xlabel='Simulation time [s]', ylabel='Drift [m]')
    axes[1, 0].plot(imu[stationary, 0], gyro_error[stationary], lw=0.5)
    axes[1, 0].axhline(np.mean(gyro_error[stationary]), color='orange', label='Mean bias')
    axes[1, 0].set(title='Gyro minus true rate while stationary', xlabel='Simulation time [s]', ylabel='Rate [rad/s]')
    axes[1, 1].plot(truth[:, 1], truth[:, 2], label='Truth')
    axes[1, 1].plot(vo[:, 1], vo[:, 2], label='VO', alpha=0.8)
    axes[1, 1].scatter(gps[:, 1], gps[:, 2], s=3, alpha=0.3, label='GPS')
    axes[1, 1].set(title='Recorded track', xlabel='ENU x [m]', ylabel='ENU y [m]')
    axes[1, 1].axis('equal')
    for ax in axes.flat:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.suptitle(f"Sensor characterisation, seed {manifest['seed']}")
    fig.tight_layout()
    fig.savefig(run/'characterization.png', dpi=140)
    plt.close(fig)
    (run/'characterization.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    analyze(args.run)
