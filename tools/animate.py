#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Render an orthographic comparison from a Panda --geometry --compare trace."""

import argparse
import csv
from pathlib import Path

import numpy as np
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFilter, ImageFont

from check_trace import check_trace

W, H = 480, 380
SCALE = 395
# Camera at 65 degrees above the horizontal. Positive camera depth faces the viewer.
C, S = np.cos(np.radians(65)), np.sin(np.radians(65))
CAMERA = np.array([[1., 0., 0.], [0., -S, -C], [0., -C, S]])
ORIGIN = np.array([W * .52, H * .68, 0.])
INK, TEAL, ALERT = '#193344', '#007869', '#b13b1f'


def font(size, weight='normal'):
    prop = font_manager.FontProperties(family='DejaVu Sans', weight=weight)
    return ImageFont.truetype(font_manager.findfont(prop), size)


HEAD, METRIC, SMALL = font(19, 'bold'), font(18, 'bold'), font(15)
YY, XX = np.mgrid[:2*H, :2*W] / 2
h_grid = np.abs(((XX - ORIGIN[0]) / SCALE * 10 + .5) % 1 - .5)
v_grid = np.abs(((YY - ORIGIN[1]) / (S * SCALE) * 10 + .5) % 1 - .5)
floor = np.where((np.minimum(h_grid, v_grid) < .011)[..., None],
                 [217, 227, 231], [242, 247, 249]).astype('uint8')


def capsule(rgb, depth, a, b, radius, colour):
    """Intersect camera rays with a segment swept by a ball, including both caps."""
    x0, y0 = np.maximum(0, np.floor((np.minimum(a, b)[:2] - radius) * 2)).astype(int)
    x1, y1 = np.ceil((np.maximum(a, b)[:2] + radius) * 2).astype(int) + 1
    region = np.s_[y0:y1, x0:x1]
    x, y = XX[region], YY[region]
    z = depth[region]
    image = rgb[region]

    def surface(front, hit, cx, cy, cz):
        nx, ny = (x[front] - cx) / radius, (y[front] - cy) / radius
        nz = (hit[front] - cz) / radius
        light = np.maximum(0, -.38 * nx - .62 * ny + .68 * nz)
        specular = np.maximum(0, -.21 * nx - .34 * ny + .916 * nz) ** 28
        values = np.array(colour) * (.44 + .65 * light[:, None]) + 85 * specular[:, None]
        image[front] = np.clip(values, 0, 255)
        z[front] = hit[front]

    for cx, cy, cz in (a, b):
        delta = radius**2 - (x - cx)**2 - (y - cy)**2
        hit = cz + np.sqrt(np.maximum(0, delta))
        surface((delta >= 0) & (hit > z), hit, cx, cy, cz)
    dx, dy, dz = b - a
    planar = dx*dx + dy*dy
    if planar < 1e-10:
        return
    # Maximize depth along the segment for each ray in the projected cylinder.
    t = ((x - a[0])*dx + (y - a[1])*dy) / planar
    height = radius**2 - (x - a[0] - t*dx)**2 - (y - a[1] - t*dy)**2
    arc = np.sqrt(np.maximum(0, height) / (planar + dz*dz))
    t += dz * arc / np.sqrt(planar)
    cz = a[2] + t*dz
    hit = cz + arc*np.sqrt(planar)
    valid = (t > 0) & (t < 1) & (height >= 0)
    front = valid & (hit > z)
    surface(front, hit, a[0] + t[front]*dx, a[1] + t[front]*dy, cz[front])


def panel(row, prefix):
    def point(name, shadow=False):
        x, y, z = [row[f'{name}_{axis}_m'] for axis in 'xyz']
        p = [x + .14*z, y - .12*z, 0] if shadow else [x, y, z]
        return ORIGIN + SCALE * (CAMERA @ p)

    # Project onto the z=0 grid to make the elevation of the wrist easier to read.
    shadow = Image.new('L', (W, H))
    brush = ImageDraw.Draw(shadow)
    previous = tuple(ORIGIN[:2])
    for name in [*(f'{prefix}link{i}' for i in range(1, 8)), 'sphere1', 'sphere2']:
        x, y = point(name, shadow=True)[:2]
        r = SCALE * row[name.removeprefix(prefix) + '_radius_m']
        if 'link' in name:
            brush.line([previous, (x, y)], fill=28, width=round(2*r))
            previous = (x, y)
        brush.ellipse((x-r, y-r*S, x+r, y+r*S), fill=28)
    shade = shadow.filter(ImageFilter.GaussianBlur(8)).resize((W*2, H*2))
    rgb = floor - np.asarray(shade)[..., None]
    depth = np.full(XX.shape, -np.inf)
    gap = row[prefix + 'sphere_gap_m'] * 1000
    start = ORIGIN
    for i in range(1, 8):
        end = point(f'{prefix}link{i}')
        colour = (34, 144, 141) if i % 2 else (46, 77, 95)
        capsule(rgb, depth, start, end, SCALE * row[f'link{i}_radius_m'], colour)
        start = end
    for i in (1, 2):
        center = point(f'sphere{i}')
        colour = (227, 90, 51) if gap < 0 and i == 1 else (235, 155, 71)
        capsule(rgb, depth, center, center, SCALE * row[f'sphere{i}_radius_m'], colour)
    frame = Image.fromarray(rgb).resize((W, H), Image.Resampling.LANCZOS)
    draw = ImageDraw.Draw(frame)
    x, y = point('goal')[:2]
    draw.ellipse((x-10, y-10, x+10, y+10), outline='white', width=6)
    draw.ellipse((x-8, y-8, x+8, y+8), outline=INK, width=2)
    draw.line((x-12, y, x+12, y), fill=INK, width=1)
    draw.line((x, y-12, x, y+12), fill=INK, width=1)
    return frame


def draw(row):
    frame = Image.new('RGB', (2*W+2, H+100), 'white')
    d = ImageDraw.Draw(frame)
    for x, label, prefix in ((0, 'NEO', ''), (W+2, 'No sphere input', 'unaware_')):
        gap = 1000 * row[prefix + 'sphere_gap_m']
        d.text((x+18, 17), label, font=HEAD, fill=INK)
        d.text((x+W-18, 18), f'{gap:.1f} mm', font=METRIC, anchor='ra',
               fill=ALERT if gap < 0 else TEAL)
        frame.paste(panel(row, prefix), (x, 54))
    t = row['time_s']
    d.text((18, H+68), f'Panda    /    {t:.2f} s', fill=INK, font=SMALL)
    d.text((2*W-17, H+68), 'Nearest sphere gap', fill=INK, font=SMALL, anchor='ra')
    d.line((193, H+78, 763, H+78), fill='#d7e2e6', width=3)
    d.line((193, H+78, 193 + 285*t, H+78), fill=TEAL, width=3)
    return frame


def render(trace: Path, destination: Path) -> None:
    check_trace(trace)
    with trace.open(encoding='utf-8', newline='') as stream:
        samples = [{key: float(value) for key, value in row.items()}
                   for row in csv.DictReader(stream)]
    if 'goal_x_m' not in samples[0]:
        raise ValueError('Run neo_demo with --geometry --compare --csv first')
    # Show the closest approach in slow motion. The timestamps come from the trace.
    ticks = [*range(0, 80, 2), *range(80, 201, 6)]
    frames = [draw(samples[i]) for i in ticks]
    palette = frames[ticks.index(36)].quantize(256)
    images = [frame.quantize(palette=palette, dither=Image.Dither.NONE) for frame in frames]
    images[0].save(destination, save_all=True, append_images=images[1:], loop=0,
                   duration=[450] + [80]*(len(images)-2) + [1050], optimize=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    render(args.csv, args.output)
