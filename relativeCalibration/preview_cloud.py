#!/usr/bin/env python3
"""Plot raw lidar-frame XYZ projections to help select a plane ROI."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from solve_lidar_to_base import load_cloud


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cloud', type=Path)
    parser.add_argument('output', type=Path, help='New .png preview path')
    parser.add_argument('--frame-id', default='laser_link')
    parser.add_argument('--range-m', type=float, default=6.0)
    parser.add_argument('--roi-min', nargs=3, type=float)
    parser.add_argument('--roi-max', nargs=3, type=float)
    args = parser.parse_args()
    if args.output.suffix != '.png' or args.output.exists():
        parser.error('output must be a new .png file')
    if not np.isfinite(args.range_m) or args.range_m <= 0:
        parser.error('--range-m must be positive and finite')
    if (args.roi_min is None) != (args.roi_max is None):
        parser.error('supply both ROI bounds or neither')
    if args.roi_min is not None:
        lo, hi = np.array(args.roi_min), np.array(args.roi_max)
        if not np.isfinite([lo, hi]).all() or np.any(lo >= hi):
            parser.error('ROI bounds must be finite and min < max on each axis')
    try:
        xyz = load_cloud(args.cloud, args.frame_id)
        xyz = xyz[np.linalg.norm(xyz, axis=1) <= args.range_m]
        if not len(xyz):
            raise ValueError('No points in display range')
        selected = np.zeros(len(xyz), dtype=bool)
        if args.roi_min is not None:
            selected = np.all((xyz >= lo) & (xyz <= hi), axis=1)
        rng = np.random.default_rng(0)
        fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.7), constrained_layout=True)
        for ax, (i, j) in zip(axes, [(0, 1), (0, 2), (1, 2)]):
            for mask, color, label in [(~selected, '#688395', 'Other'), (selected, '#d45e21', 'ROI')]:
                subset = xyz[mask]
                if len(subset) > 24000:
                    subset = subset[rng.choice(len(subset), 24000, replace=False)]
                if len(subset):
                    ax.scatter(subset[:, i], subset[:, j], c=color, s=1, linewidths=0,
                               alpha=0.6, label=label)
            ax.axvline(0, color='#acb8bd', lw=.6)
            ax.axhline(0, color='#acb8bd', lw=.6)
            ax.set(xlabel=f'{"xyz"[i]} (m)', ylabel=f'{"xyz"[j]} (m)', aspect='equal')
            ax.grid(alpha=.22)
        fig.suptitle(f'{args.cloud.name}  |  {args.frame_id} (raw sensor axes)  |  ROI: {selected.sum()} pts')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('xb') as stream:
            fig.savefig(stream, format='png', dpi=150)
        print(f'Saved {args.output}')
    except (OSError, ValueError) as exc:
        parser.exit(1, f'Preview failed: {exc}\n')


if __name__ == '__main__':
    main()
