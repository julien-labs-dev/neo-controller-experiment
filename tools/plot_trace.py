#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Render the first second of the Panda comparison from neo_demo --compare."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
from matplotlib import pyplot as plt  # noqa: E402


def draw(trace: Path, destination: Path) -> None:
    with trace.open(encoding='utf-8', newline='') as stream:
        samples = list(csv.DictReader(stream))[:101]
    if len(samples) < 101 or 'unaware_sphere_gap_m' not in samples[0]:
        raise ValueError('Run neo_demo --robot panda --compare --csv trace.csv first')
    time = [float(s['time_s']) for s in samples]
    if time != sorted(time) or time[0] != 0 or time[-1] != 1:
        raise ValueError('Expected 101 ticks at 100 Hz starting at zero')

    ink, muted, teal, red = '#172d3a', '#405a68', '#007869', '#b14824'
    fig, ax = plt.subplots(figsize=(10.5, 4.65))
    fig.subplots_adjust(left=.085, bottom=.16, right=.965, top=.75)
    fig.text(.035, .91, 'Clearance to the nearest sphere', size=19, weight='bold', color=ink)
    fig.text(.035, .84, 'Panda    /    100 Hz    /    Two spheres, one moving', size=11, color=muted)
    ax.set_xlim(0, 1)
    ax.set_ylim(-36, 200)
    ax.set_xticks([i / 10 for i in range(11)])
    ax.set_yticks([0, 50, 100, 150, 200])
    ax.set_xlabel('Time (s)', color=muted)
    ax.set_ylabel('Gap (mm)', color=muted)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0, pad=6, colors=muted)
    ax.grid(axis='y', color='#dbe4e9')
    ax.axhspan(-36, 0, color='#fef1e9')
    ax.axhline(0, color='#905342', lw=1.1)
    ax.text(.99, -22, 'Overlap', ha='right', color=red)
    for key, label, color, style, offset in [
        ('sphere_gap_m', 'NEO', teal, '-', (-31, 31)),
        ('unaware_sphere_gap_m', 'No sphere input', red, '--', (58, -4)),
    ]:
        y = [float(s[key]) * 1000 for s in samples]
        i = y.index(min(y))
        ax.plot(time, y, color=color, label=label, linewidth=2.6, linestyle=style)
        ax.scatter(time[i], y[i], s=56, edgecolor='white', color=color, zorder=5)
        ax.annotate(f'{y[i]:.1f} mm', (time[i], y[i]), xytext=offset,
                    textcoords='offset points', weight='bold', color=color, fontsize=11,
                    arrowprops={'arrowstyle': '-', 'color': color}, zorder=6)
    fig.legend(loc='upper right', bbox_to_anchor=(.975, .975), frameon=False, labelcolor=ink)
    fig.savefig(destination, dpi=160, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    draw(args.csv, args.output)
