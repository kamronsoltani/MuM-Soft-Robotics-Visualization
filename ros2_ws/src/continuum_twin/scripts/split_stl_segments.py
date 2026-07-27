#!/usr/bin/env python3
"""Split one vertical robot STL into equal-height segments for bent RViz display."""

from __future__ import annotations

import argparse
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Split a robot STL into 4 Z slices (segment_1.stl ... segment_4.stl).'
    )
    parser.add_argument('input_stl', help='Full robot mesh (vertical, tip along +Z).')
    parser.add_argument(
        '-o',
        '--output-dir',
        default='.',
        help='Output directory for segment_1.stl ... segment_N.stl',
    )
    parser.add_argument('-n', '--segments', type=int, default=4)
    parser.add_argument('--scale', type=float, default=1.0, help='Scale mesh before splitting.')
    args = parser.parse_args()

    try:
        import numpy as np
        import trimesh
    except ImportError as exc:
        raise SystemExit(
            'Missing dependency. Install with:\n  pip install trimesh numpy'
        ) from exc

    mesh = trimesh.load(args.input_stl, force='mesh')
    if args.scale != 1.0:
        mesh.apply_scale(args.scale)

    bounds = mesh.bounds
    x_mid = 0.5 * (bounds[0][0] + bounds[1][0])
    y_mid = 0.5 * (bounds[0][1] + bounds[1][1])
    x_pad = (bounds[1][0] - bounds[0][0]) * 0.6 + 1e-3
    y_pad = (bounds[1][1] - bounds[0][1]) * 0.6 + 1e-3
    z_min = bounds[0][2]
    z_max = bounds[1][2]

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    for index in range(args.segments):
        z0 = z_min + (z_max - z_min) * index / args.segments
        z1 = z_min + (z_max - z_min) * (index + 1) / args.segments
        z_mid = 0.5 * (z0 + z1)
        z_extent = max(z1 - z0, 1e-4)

        cutter = trimesh.creation.box(extents=[x_pad * 2, y_pad * 2, z_extent + 1e-4])
        cutter.apply_translation([x_mid, y_mid, z_mid])

        segment = mesh.intersection(cutter)
        if segment.is_empty:
            print(f'Warning: segment {index + 1} is empty — check STL orientation/units.')
            continue

        segment = segment.copy()
        segment.apply_translation([0.0, 0.0, -z_mid])

        output_path = out_dir / f'segment_{index + 1}.stl'
        segment.export(str(output_path))
        print(f'Wrote {output_path}  (z in [{z0:.4f}, {z1:.4f}] m, centered on z=0)')


if __name__ == '__main__':
    main()
