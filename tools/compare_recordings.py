#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Compare valid public sensor fields over the same stationary time interval."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from lrs_localization.protocol import parse


def fingerprints(bag, before):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    topics = {'/localization/'+k: k for k in ['gps', 'vo', 'imu']}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
    data = {k: [] for k in topics.values()}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        m = parse(topics[topic], deserialize_message(raw, types[topic]))
        if m.stamp < before*1e9:
            data[m.kind].append((m.stamp, m.value.astype('<f8').tobytes()+m.covariance.astype('<f8').tobytes()))
    result = {}
    for kind, samples in data.items():
        digest = hashlib.sha256()
        for stamp, raw in sorted(samples):
            digest.update(np.array([stamp], dtype='<i8').tobytes())
            digest.update(raw)
        result[kind] = dict(count=len(samples), sha256=digest.hexdigest())
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('first', type=Path)
    parser.add_argument('second', type=Path)
    parser.add_argument('--before', type=float, default=24.)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    a, b = fingerprints(args.first, args.before), fingerprints(args.second, args.before)
    report = dict(first=str(args.first), second=str(args.second), before_sim_seconds=args.before,
                  fields='GPS xyz/R; VO body velocity/yaw/R; IMU Z/variance; header stamps and validated frames',
                  first_fingerprints=a, second_fingerprints=b, bitwise_equal=a == b)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
