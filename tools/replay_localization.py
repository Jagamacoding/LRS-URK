#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
# AI assistance: timestamped offline replay of the own EKF.
"""Offline estimator reads ONLY sensor topics; evaluation is a separate program."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from lrs_localization.filter import Fusion, Settings
from lrs_localization.protocol import parse


def interval(text):
    return tuple(map(float, text.split(':')))


def replay(bag, output, gps_outage=None, vo_outage=None, outlier=None, params=None):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    topics = {'/localization/'+kind: kind for kind in ['gps', 'vo', 'imu']}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
    values = yaml.safe_load(params.read_text())['localization_estimator']['ros__parameters'] if params else {}
    values.pop('use_sim_time', None)
    fusion = Fusion(Settings(**values))
    output.mkdir(parents=True, exist_ok=True)
    rows, last, injected = [], -1, False

    def collect(outputs):
        nonlocal last
        for stamp, x, P in outputs:
            if stamp-last >= 20_000_000:
                rows.append([stamp*1e-9, *x, *np.diag(P)])
                last = stamp

    while reader.has_next():
        topic, raw, _ = reader.read_next()
        kind = topics[topic]
        measurement = parse(kind, deserialize_message(raw, types[topic]))
        t = measurement.stamp*1e-9
        outage = gps_outage if kind == 'gps' else vo_outage if kind == 'vo' else None
        if outage is not None and outage[0] <= t < outage[1]:
            continue
        if kind == 'gps' and outlier is not None and t >= outlier and not injected:
            measurement.value += np.array([6., 0, 0])
            injected = True
        collect(fusion.add(measurement))
    collect(fusion.flush())
    if not rows:
        raise RuntimeError('No initialized estimate')
    with (output/'estimate.csv').open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['sim_time', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'yaw', 'bias',
                         'P_x', 'P_y', 'P_z', 'P_vx', 'P_vy', 'P_vz', 'P_yaw', 'P_bias'])
        writer.writerows(rows)
    report = dict(bag=str(bag), settings=vars(fusion.settings), counts=fusion.counts,
                  rejected=fusion.rejections, final_state=fusion.filter.x.tolist(),
                  covariance_min_eigenvalue=float(np.linalg.eigvalsh(fusion.filter.P).min()),
                  gps_outage=gps_outage, vo_outage=vo_outage, injected_outlier=outlier if injected else None)
    (output/'replay.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--gps-outage', type=interval)
    parser.add_argument('--vo-outage', type=interval)
    parser.add_argument('--gps-outlier', type=float)
    parser.add_argument('--params', type=Path, help='Estimator ROS YAML; defaults use Settings')
    args = parser.parse_args()
    replay(args.bag, args.output, args.gps_outage, args.vo_outage, args.gps_outlier, args.params)
