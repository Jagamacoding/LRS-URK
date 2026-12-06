#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Build and test a checkout, preserving exact commands and environment evidence."""
import argparse
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import numpy as np


def verify(output, sensors=False, symlink=False):
    root = Path(__file__).resolve().parents[1]
    output.mkdir(parents=True, exist_ok=True)
    distro = os.environ.get('ROS_DISTRO', '')
    packages = ['lrs_assignment1', 'lrs_localization']
    if sensors:
        packages.insert(0, 'localization_sensor_sim')
    colcon = [sys.executable, shutil.which('colcon')]
    commands = [colcon+['build', '--packages-select', *packages, '--executor', 'sequential']+
                (['--symlink-install'] if symlink else []),
                colcon+['test', '--packages-select', *packages, '--event-handlers', 'console_direct+'],
                colcon+['test-result', '--verbose']]
    report = dict(commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip(),
                  git_status=subprocess.check_output(['git', 'status', '--short'], cwd=root, text=True),
                  platform=platform.platform(), os_release=platform.freedesktop_os_release(),
                  ros_distro=distro, python=sys.version, python_executable=sys.executable,
                  numpy=np.__version__, packages=packages, symlink_install=symlink, steps=[], passed=False)
    env = os.environ.copy()
    env.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    env.setdefault('CMAKE_BUILD_PARALLEL_LEVEL', '2')
    env.setdefault('MAKEFLAGS', '-j2')
    try:
        for name, command in zip(['build', 'test', 'results'], commands):
            print(f'Verifying {name}: {root}', flush=True)
            with (output/f'{name}.log').open('w') as log:
                result = subprocess.run(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT)
            report['steps'].append(dict(step=name, command=command, returncode=result.returncode))
            if result.returncode:
                raise RuntimeError(f'{name} failed: see {output/name}.log')
        report['test_summary'] = (output/'results.log').read_text()
        # A successful empty test discovery must never count as verification.
        summary = re.search(r'Summary: (\d+) tests, 0 errors, 0 failures', report['test_summary'])
        if not summary or int(summary.group(1)) < (23 if sensors else 13):
            raise RuntimeError('No successful test summary')
        report['passed'] = True
    except Exception as exc:
        report['error'] = repr(exc)
    finally:
        (output/'verification.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--sensors', action='store_true')
    parser.add_argument('--symlink-install', action='store_true')
    args = parser.parse_args()
    raise SystemExit(verify(args.output.resolve(), args.sensors, args.symlink_install))
