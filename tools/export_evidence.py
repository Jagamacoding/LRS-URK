#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Copy explicit evidence from an ignored run; keep large raw logs out of git."""
import argparse
from pathlib import Path
import shutil
import tarfile


def export(run, output, bag=False):
    output.mkdir(parents=True, exist_ok=True)
    for name in ['manifest.json', 'characterization.json', 'characterization.png',
                 'replay.json', 'evaluation.json', 'evaluation.png', 'subscriptions.json',
                 'flight.json', 'flight.png', 'monitor.log', 'mission.log']:
        if (run/name).is_file():
            shutil.copy2(run/name, output/name)
    if (run/'estimate.csv').is_file():
        import gzip
        with (run/'estimate.csv').open('rb') as src, gzip.open(output/'estimate.csv.gz', 'wb') as dst:
            shutil.copyfileobj(src, dst)
    if bag:
        with tarfile.open(output/'bag.tar.gz', 'w:gz') as archive:
            archive.add(run/'bag', arcname='bag')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--bag', action='store_true')
    args = parser.parse_args()
    export(args.run, args.output, args.bag)
