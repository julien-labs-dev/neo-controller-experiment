#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Prepare a local draft bundle. No credentials or network access required."""

import argparse
import hashlib
from pathlib import Path
import re
import subprocess
import tarfile
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from check_trace import check_trace, read_trace

ROOT = Path(__file__).resolve().parents[1]


def add_reference(source: Path, docs: Path, stem: str) -> None:
    """Keep local ignored files out of the documentation archive."""
    config = (ROOT / 'docs' / 'Doxyfile').read_text(encoding='utf-8')
    with TemporaryDirectory() as work:
        scratch = Path(work)
        # Generate against tracked inputs alone. The bundle includes the
        # source tree so that relative links in Markdown still work offline.
        with tarfile.open(source, 'r:gz') as checkout, tarfile.open(docs, 'w:gz') as archive:
            for entry in checkout:
                if not entry.isfile():
                    continue
                archive.addfile(entry, checkout.extractfile(entry))
                rel = Path(entry.name).relative_to(stem)
                if (rel.as_posix() in ('CREDITS.md', 'docs/api.md') or
                        (rel.parent.as_posix() == 'include/neo' and rel.suffix == '.hpp')):
                    item = scratch / rel
                    item.parent.mkdir(parents=True, exist_ok=True)
                    item.write_bytes(checkout.extractfile(entry).read())
            subprocess.run(['doxygen', '-'], input=config, encoding='utf-8', cwd=scratch,
                           check=True)
            api = scratch / 'build' / 'api'
            content = (api / 'index.html').read_text(encoding='utf-8')
            if not all(name in content for name in ('OpenAI Codex', 'Credits and sources')):
                raise ValueError('The API must include its AI disclosure and credits')
            archive.add(api, arcname=f'{stem}/build/api')


def reference_row(model: str, rows: list[dict[str, float]]) -> str:
    def mean(key):
        return sum(row[key] for row in rows) / len(rows)

    def minimum(key):
        return min(row[key] for row in rows) * 1000

    return (f"| `{model}` | {1000 * mean('position_error_m'):.1f} | "
            f"{mean('orientation_error_rad'):.4f} | {minimum('sphere_gap_m'):.1f} | "
            f"{minimum('unaware_sphere_gap_m'):.1f} | {minimum('swept_gap_m'):.1f} | "
            f"{sum(row['active_obstacle'] for row in rows):.0f} |")


def verify_results(demo: Path, trace: Path) -> None:
    """Check published measurements against the same executable shipped as source."""
    table = (ROOT / 'docs' / 'validation.md').read_text(encoding='utf-8').splitlines()
    overview = (ROOT / 'README.md').read_text(encoding='utf-8')
    with TemporaryDirectory() as work:
        for model in ('panda', 'ur5e', 'iiwa14', 'axis09'):
            path = trace if model == 'panda' else Path(work) / f'{model}.csv'
            subprocess.run([str(demo.resolve()), '--robot', model, '--compare', '--geometry',
                            '--csv', str(path)], check=True)
            rows = read_trace(path)
            row = reference_row(model, rows)
            if row not in table:
                raise ValueError(f'Update docs/validation.md after reviewing this result:\n{row}')
            if model == 'panda':
                check_trace(path)
                for key in ('sphere_gap_m', 'unaware_sphere_gap_m'):
                    value = 1000 * min(item[key] for item in rows)
                    if f'{value:.1f} mm' not in overview:
                        raise ValueError(f'Check README.md against {key} = {value:.1f} mm')


def create(tag: str, demo: Path, output: Path) -> None:
    version = ET.parse(ROOT / 'package.xml').findtext('version')
    cmake = (ROOT / 'CMakeLists.txt').read_text(encoding='utf-8')
    citation = (ROOT / 'CITATION.cff').read_text(encoding='utf-8')
    if (not re.fullmatch(r'v[0-9]+\.[0-9]+\.[0-9]+', tag) or tag != 'v' + str(version)
            or f'project(neo_controller VERSION {version} ' not in cmake
            or f'version: "{version}"' not in citation.splitlines()):
        raise ValueError('Tag, CMake project, ROS package and citation versions must agree')
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT):
        raise ValueError('Release from a clean checkout')
    output.mkdir(parents=True, exist_ok=False)
    stem = f'neo-controller-{tag}'
    source = output / f'{stem}.tar.gz'
    docs = output / f'{stem}-docs.tar.gz'
    trace = output / 'panda.csv'
    verify_results(demo, trace)
    subprocess.run(['git', 'archive', '--format=tar.gz', f'--prefix={stem}/',
                    '-o', str(source.resolve()), 'HEAD'], cwd=ROOT, check=True)
    add_reference(source, docs, stem)
    with (output / 'SHA256SUMS').open('w', encoding='ascii', newline='\n') as checksums:
        for file in (source, docs, trace):
            checksums.write(f'{hashlib.sha256(file.read_bytes()).hexdigest()}  {file.name}\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tag', required=True)
    parser.add_argument('--demo', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    create(args.tag, args.demo, args.out)
