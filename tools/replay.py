#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run the C++ demo for every arm and build an offline, interactive replay."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from check_trace import check_trace

ARMS = {'panda': 7, 'ur5e': 6, 'iiwa14': 7, 'axis09': 9}


def scene(path: Path, dof: int) -> dict:
    with path.open(encoding='utf-8', newline='') as stream:
        samples = [{key: float(value) for key, value in row.items()}
                   for row in csv.DictReader(stream)]
    if len(samples) != 500:
        raise ValueError(f'Incomplete trace for {path.name}')

    def point(sample, name):
        return [round(sample[f'{name}_{axis}_m'], 6) for axis in 'xyz']

    first = samples[0]
    links = [f'link{i+1}' for i in range(dof)]
    spheres = ['sphere1', 'sphere2']
    frames = []
    for row in samples:
        frames.append({
            't': round(row['time_s'], 2),
            'arm': [point(row, link) for link in links],
            'baseline': [point(row, 'unaware_' + link) for link in links],
            'balls': [point(row, name) for name in spheres],
            'speed': [round(row[f'dq{i+1}_rad_s'], 6) for i in range(dof)],
            'gap': round(row['sphere_gap_m'] * 1000, 3),
            'blind': round(row['unaware_sphere_gap_m'] * 1000, 3),
            'error': round(row['position_error_m'] * 1000, 4),
            'angle': round(row['orientation_error_rad'], 6),
            'active': bool(row['active_obstacle']),
            'kkt': float(f"{row['kkt']:.4g}"),
        })
    return {
        'goal': point(first, 'goal'),
        'radii': [first[link + '_radius_m'] for link in links],
        'obstacles': [first[name + '_radius_m'] for name in spheres],
        'frames': frames,
    }


def render(demo: Path, output: Path) -> None:
    if output.suffix.lower() != '.html' or output.resolve() == Path(__file__).with_suffix('.html').resolve():
        raise ValueError('Choose a separate .html output file')
    data = {}
    with TemporaryDirectory() as work:
        for name, dof in ARMS.items():
            trace = Path(work) / f'{name}.csv'
            subprocess.run([str(demo.resolve()), '--robot', name, '--compare',
                            '--geometry', '--csv', str(trace)], check=True)
            if name == 'panda':
                check_trace(trace)
            data[name] = scene(trace, dof)
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf-8')
    payload = json.dumps(data, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    output.write_text(template.replace('/*NEO_DATA*/', payload), encoding='utf-8')
    print(f'Open {output.resolve()} in a browser.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', type=Path, required=True, help='Path to the built neo_demo')
    parser.add_argument('--output', type=Path, required=True, help='Destination HTML file')
    args = parser.parse_args()
    render(args.demo, args.output)
