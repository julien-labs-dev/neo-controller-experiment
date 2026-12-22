#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check a five-second Panda comparison trace without third-party dependencies."""

import argparse
import csv
import math
from pathlib import Path


def check_geometry(row: dict[str, float], tick: int) -> None:
    """Reconstruct both surface gaps from the exported primitives alone."""
    def point(name):
        return tuple(row[f'{name}_{axis}_m'] for axis in 'xyz')

    if math.dist(point('link7'), tuple(row[f'{a}_m'] for a in 'xyz')) > 1e-10:
        raise ValueError(f'Flange position mismatch at tick {tick}')
    for prefix in ('', 'unaware_'):
        start = (0.0, 0.0, 0.0)
        closest = math.inf
        for i in range(1, 8):
            end = point(f'{prefix}link{i}')
            axis = [b - a for a, b in zip(start, end)]
            norm2 = sum(v * v for v in axis)
            for sphere in ('sphere1', 'sphere2'):
                center = point(sphere)
                dot = sum((p - a) * v for p, a, v in zip(center, start, axis))
                t = min(1.0, max(0.0, dot / norm2)) if norm2 else 0.0
                contact = [a + t * v for a, v in zip(start, axis)]
                gap = (math.dist(center, contact) - row[f'link{i}_radius_m']
                       - row[f'{sphere}_radius_m'])
                closest = min(closest, gap)
            start = end
        if abs(row[prefix + 'sphere_gap_m'] - closest) > 1e-10:
            raise ValueError(f'Inconsistent collision geometry at tick {tick}')


def check_trace(path: Path) -> None:
    with path.open(encoding='utf-8', newline='') as stream:
        rows = [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]
    if len(rows) != 500:
        raise ValueError(f'Expected 500 rows in {path}, got {len(rows)}')
    for tick, row in enumerate(rows):
        if not all(math.isfinite(x) for x in row.values()):
            raise ValueError(f'Non-finite data at tick {tick}')
        if abs(row['time_s'] - tick * 0.01) > 1e-10:
            raise ValueError(f'Incorrect timestamp at tick {tick}')
        if row['clearance_m'] < 0.004 or row['kkt'] >= 1e-5:
            raise ValueError(f'Unsafe sample or poor QP residual at tick {tick}')
        if 'goal_x_m' in row:
            check_geometry(row, tick)
        if tick > 0:
            previous = rows[tick - 1]
            for joint in range(1, 8):
                pos, vel = f'q{joint}_rad', f'dq{joint}_rad_s'
                if abs(previous[pos] + 0.01 * previous[vel] - row[pos]) > 1e-10:
                    raise ValueError(f'Inconsistent joint {joint} at tick {tick}')

    closest = min(row['sphere_gap_m'] for row in rows)
    baseline = min(row['unaware_sphere_gap_m'] for row in rows)
    active = sum(row['active_obstacle'] for row in rows)
    if not (0.048 < closest < 0.050 and -0.018 < baseline < -0.016 and 40 <= active <= 50):
        raise ValueError('The comparison no longer reproduces the documented obstacle encounter')
    if max(rows[-1]['position_error_m'], rows[-1]['orientation_error_rad']) >= 1e-4:
        raise ValueError('The last recorded flange pose is outside the convergence tolerance')
    print(f'500 samples verified. Closest sphere gap {1000*closest:.1f} mm, '
          f'baseline {1000*baseline:.1f} mm, active for {int(active)} ticks.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    check_trace(parser.parse_args().csv)
