#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Validate one ten-second moving Panda cycle without third-party dependencies."""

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
    error = math.dist(point('link7'), point('goal'))
    if abs(error - row['position_error_m']) > 1e-10:
        raise ValueError(f'Inconsistent tracking error at tick {tick}')
    for prefix in ('', 'unaware_'):
        start = (0.0, 0.0, 0.0)
        closest = math.inf
        for i in range(1, 8):
            end = point(f'{prefix}link{i}')
            axis = [b - a for a, b in zip(start, end)]
            norm2 = sum(v * v for v in axis)
            for sphere in ('sphere1', 'sphere2', 'sphere3', 'sphere4'):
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


def read_trace(path: Path) -> list[dict[str, float]]:
    with path.open(encoding='utf-8', newline='') as stream:
        return [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]


def check_trace(path: Path) -> None:
    rows = read_trace(path)
    if len(rows) != 1000:
        raise ValueError(f'Expected 1000 rows in {path}, got {len(rows)}')
    required = {'swept_gap_m', 'unaware_sphere_gap_m', 'sphere4_radius_m', 'link7_radius_m'}
    if not required.issubset(rows[0]) or 'q8_rad' in rows[0]:
        raise ValueError('Use the moving Panda scenario with --compare --geometry --csv PATH')
    for tick, row in enumerate(rows):
        if not all(math.isfinite(x) for x in row.values()):
            raise ValueError(f'Non-finite data at tick {tick}')
        if abs(row['time_s'] - tick * 0.01) > 1e-10:
            raise ValueError(f'Incorrect timestamp at tick {tick}')
        if not (0.004 < row['swept_gap_m'] <= row['clearance_m']) or row['kkt'] >= 1e-5:
            raise ValueError(f'Unsafe sample or poor QP residual at tick {tick}')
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
    if not (0.026 < closest < 0.027 and -0.073 < baseline < -0.071 and 585 <= active <= 605):
        raise ValueError('The comparison no longer reproduces the documented obstacle encounter')
    for name in ('goal', 'sphere1', 'sphere2', 'sphere3', 'sphere4'):
        axes = [[row[f'{name}_{a}_m'] for row in rows] for a in 'xyz']
        if max(max(values) - min(values) for values in axes) < 0.15:
            raise ValueError(f'{name} did not complete its expected sweep')
    print(f'1000 samples verified. Closest sphere gap {1000*closest:.1f} mm, '
          f'baseline {1000*baseline:.1f} mm, active for {int(active)} ticks.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    try:
        check_trace(parser.parse_args().csv)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
