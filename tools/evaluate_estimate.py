#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Separate offline truth comparison. No publishers and no estimator feedback."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from analyze_localization import read_bag, stats


def evaluate(bag, output):
    data = read_bag(bag)
    truth = data['truth']
    estimates = np.genfromtxt(output/'estimate.csv', delimiter=',', names=True)
    ts = estimates['sim_time']
    xyz = np.column_stack([estimates[k] for k in ['x', 'y', 'z']])
    truth_xyz = np.column_stack([np.interp(ts, truth[:, 0], truth[:, c]) for c in [1, 2, 3]])
    true_yaw = np.interp(ts, truth[:, 0], np.unwrap(truth[:, 4]))
    yaw_error = (estimates['yaw']-true_yaw+np.pi) % (2*np.pi)-np.pi
    error = xyz-truth_xyz
    report = dict(position_error_m=stats(error), position_rmse_3d_m=float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
                  yaw_error_deg=stats(np.degrees(yaw_error)), final_bias_rad_s=float(estimates['bias'][-1]),
                  finite=bool(np.all(np.isfinite(estimates.view(float)))),
                  maximum_step_m=float(np.max(np.linalg.norm(np.diff(xyz, axis=0), axis=1))))
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    for i, label in enumerate('xyz'):
        line = axes[0, 0].plot(ts, error[:, i], label=label)[0]
        bound = 2*np.sqrt(estimates['P_'+label])
        axes[0, 0].plot(ts, bound, '--', lw=.5, alpha=.5, color=line.get_color())
        axes[0, 0].plot(ts, -bound, '--', lw=.5, alpha=.5, color=line.get_color())
    axes[0, 0].set(title='Position error and marginal ±2σ', xlabel='Simulation time [s]', ylabel='Error [m]')
    axes[0, 1].plot(ts, np.degrees(yaw_error))
    axes[0, 1].set(title='Yaw error', xlabel='Simulation time [s]', ylabel='Error [deg]')
    axes[1, 0].plot(ts, estimates['bias'], label='Estimated gyro bias')
    axes[1, 0].set(title='Bias estimate', xlabel='Simulation time [s]', ylabel='Bias [rad/s]')
    axes[1, 1].plot(truth[:, 1], truth[:, 2], label='Truth')
    axes[1, 1].plot(xyz[:, 0], xyz[:, 1], label='Estimate')
    axes[1, 1].set(title='ENU trajectory', xlabel='x [m]', ylabel='y [m]')
    axes[1, 1].axis('equal')
    for ax in axes.flat:
        ax.grid(alpha=.3)
        if ax.get_legend_handles_labels()[0]:
            ax.legend()
    fig.tight_layout()
    fig.savefig(output/'evaluation.png', dpi=140, bbox_inches='tight', pad_inches=.15)
    plt.close(fig)
    (output/'evaluation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    evaluate(args.bag, args.output)
