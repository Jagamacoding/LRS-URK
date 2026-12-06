#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
# AI assistance: offline flight and localization evaluation.
"""Evaluate recorded flight after shutdown; no ROS publishers or feedback path."""
import argparse
import csv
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
from analyze_localization import read_bag, stats, yaw
from evaluate_estimate import evaluate


def analyze(run):
    manifest = json.loads((run/'manifest.json').read_text())
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run/'bag'), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    names = ['/localization/estimate', '/localization/filter_status', '/mavros/setpoint_raw/local']
    reader.set_filter(rosbag2_py.StorageFilter(topics=names))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in names}
    estimates, diagnostics, commands = [], [], []
    while reader.has_next():
        topic, raw, receipt = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if topic == '/localization/filter_status':
            diagnostics.append(json.loads(msg.data))
            continue
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if topic == '/mavros/setpoint_raw/local':
            commands.append([t, msg.velocity.x, msg.velocity.y, msg.velocity.z, msg.yaw_rate])
            continue
        p, v, heading = msg.pose.pose.position, msg.twist.twist.linear, yaw(msg.pose.pose.orientation)
        c, s = math.cos(heading), math.sin(heading)
        pcov = np.array(msg.pose.covariance).reshape(6, 6)
        vcov = np.array(msg.twist.covariance).reshape(6, 6)
        estimates.append([t, p.x, p.y, p.z, c*v.x-s*v.y, s*v.x+c*v.y, v.z, heading,
                          0., *np.diag(pcov)[:3], *np.diag(vcov)[:3], pcov[5, 5], 0.])
    if not estimates or not diagnostics:
        raise RuntimeError('No live estimate/diagnostic recording')
    est = np.array(estimates)
    diag_times = np.array([d['stamp']*1e-9 for d in diagnostics])
    est[:, 8] = np.interp(est[:, 0], diag_times, [d['state'][7] for d in diagnostics])
    est[:, 16] = np.interp(est[:, 0], diag_times, [d['covariance_diagonal'][7] for d in diagnostics])
    with (run/'estimate.csv').open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['sim_time', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'yaw', 'bias',
                         'P_x', 'P_y', 'P_z', 'P_vx', 'P_vy', 'P_vz', 'P_yaw', 'P_bias'])
        writer.writerows(est)
    evaluate(run/'bag', run)
    data = read_bag(run/'bag')
    truth = data['truth']
    events = manifest['events']
    goals = [e for e in events if e['phase'] == 'GOAL']
    times = lambda phase: [e['sim_time'] for e in events if e['phase'] == phase]
    takeoff, land, done = times('MISSION_TAKEOFF'), times('MISSION_LAND'), times('MISSION_DONE')
    if not takeoff or not land or not done or len(goals) != 9:
        raise RuntimeError('Recording does not demonstrate a complete two-lap flight')
    cruising = (truth[:, 0] >= goals[1]['sim_time']) & (truth[:, 0] <= land[0])
    tp = lambda t: np.array([np.interp(t, truth[:, 0], truth[:, c]) for c in [1, 2, 3]])
    origin = np.array(goals[0]['origin'])
    corners = []
    for i, g in enumerate(goals):
        arrival = goals[i+1]['sim_time'] if i+1 < len(goals) else land[0]
        actual = tp(arrival)
        corners.append(dict(waypoint=g['waypoint'], arrival_sim_time=arrival,
                            target=g['target'], truth_xyz=actual.tolist(),
                            true_target_distance_m=float(np.linalg.norm(actual-g['target']))))
    commanded = np.array(commands)
    report = dict(seed=manifest['seed'], scenario=manifest['scenario'],
                  source_commit=manifest['source_commit'], git_status=manifest['git_status'],
                  completed=manifest['passed'] and not manifest['final_armed'],
                  goal_sequence=[g['waypoint'] for g in goals],
                  flight_sim_seconds=done[0]-takeoff[0],
                  cruise_sim_seconds=land[0]-goals[1]['sim_time'],
                  true_cruise_altitude_m=stats(truth[cruising, 3]-truth[0, 3]),
                  true_return_distance_xy_m=float(np.linalg.norm(tp(land[0])[:2]-truth[0, 1:3])),
                  true_landing_height_m=float(truth[-1, 3]-truth[0, 3]),
                  origin_from_first_estimate=origin.tolist(), corners=corners,
                  maximum_command_speed_xy_m_s=float(np.max(np.linalg.norm(commanded[:, 1:3], axis=1))),
                  last_filter_status=diagnostics[-1],
                  fault_events=[e for e in events if e['phase'] in ['GPS_OFF', 'GPS_ON', 'GPS_OUTLIER', 'VO_OFF', 'VO_ON']])
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    route = np.array([g['target'] for g in goals])
    axes[0, 0].plot(truth[:, 1], truth[:, 2], label='Truth')
    axes[0, 0].plot(est[:, 1], est[:, 2], label='EKF')
    axes[0, 0].plot(route[:, 0], route[:, 1], 'k--o', ms=3, label='Two-lap goals')
    axes[0, 0].set(title='Closed-loop ENU route', xlabel='x [m]', ylabel='y [m]')
    axes[0, 0].axis('equal')
    axes[0, 1].plot(truth[:, 0], truth[:, 3]-truth[0, 3], label='True altitude above initial ground')
    axes[0, 1].plot(est[:, 0], est[:, 3]-origin[2], label='Estimated relative altitude')
    axes[0, 1].axhline(2, color='black', ls='--', label='2 m target')
    axes[0, 1].set(title='Altitude', xlabel='Simulation time [s]', ylabel='Height [m]')
    axes[1, 0].plot(commanded[:, 0], np.linalg.norm(commanded[:, 1:3], axis=1), label='Commanded horizontal speed')
    axes[1, 0].set(title='Velocity command', xlabel='Simulation time [s]', ylabel='Speed [m/s]')
    axes[1, 1].plot(diag_times, [d['state'][7] for d in diagnostics], label='Gyro bias estimate')
    axes[1, 1].set(title='Bias and fault timeline', xlabel='Simulation time [s]', ylabel='Bias [rad/s]')
    for ax in axes.flat:
        for off, on, color in [('GPS_OFF', 'GPS_ON', 'orange'), ('VO_OFF', 'VO_ON', 'red')]:
            if times(off) and times(on) and ax is not axes[0, 0]:
                ax.axvspan(times(off)[0], times(on)[0], color=color, alpha=.12, label=off)
        if times('GPS_OUTLIER') and ax is not axes[0, 0]:
            ax.axvline(times('GPS_OUTLIER')[0], color='purple', ls=':', label='GPS outlier')
        ax.grid(alpha=.3)
        ax.legend(fontsize=8)
    fig.suptitle(f"Live {manifest['scenario']}, seed {manifest['seed']}")
    fig.tight_layout()
    fig.savefig(run/'flight.png', dpi=140, bbox_inches='tight', pad_inches=.15)
    plt.close(fig)
    (run/'flight.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ['corners', 'last_filter_status']}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    analyze(parser.parse_args().run)
