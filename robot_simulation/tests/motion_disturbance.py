"""Paired offline mapping experiment on the existing HazardScout patrol.

Run with NumPy from the repository root. Use the trace produced by offline_replay.py.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from hazardscout_sim.geometry import ANGLE_MIN, ANGLE_STEP, RANGE_MAX, RANGE_MIN, RAY_COUNT, read_world


WORLD = Path(__file__).resolve().parents[1] / 'worlds' / 'inspection.sdf'
RESOLUTION = 0.05
ORIGIN = -0.10
GRID_SIZE = 104
SCAN_STRIDE = 5
TRIALS = 20
POSITION_STEP_M = 0.025
HEADING_STEP_RAD = 0.012
RANGE_SIGMA_M = 0.03
CONDITIONS = {
    'ideal': (False, False, False),
    'position_drift': (True, False, False),
    'heading_error': (False, True, False),
    'lidar_noise': (False, False, True),
    'combined': (True, True, True),
}
METRICS = ('position_rmse_m', 'heading_rmse_deg', 'hit_endpoint_rmse_m',
           'known_coverage_pct', 'known_mismatch_pct', 'occupied_iou_pct')


def read_trajectory(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 2:
        raise ValueError('The clear-route trace must contain at least two poses')
    selected = rows[::SCAN_STRIDE]
    if selected[-1] is not rows[-1]:
        selected.append(rows[-1])
    return np.array([[float(row[key]) for key in ('x_m', 'y_m', 'yaw_rad')]
                     for row in selected])


def ideal_ranges(poses, angles, boxes):
    """Compute range to the first intersection with the shared SDF geometry."""
    direction = np.stack((np.cos(angles + poses[:, 2, None]),
                          np.sin(angles + poses[:, 2, None])), axis=-1)
    origin = poses[:, None, :2]
    parallel = np.abs(direction) < 1e-12
    divisor = np.where(parallel, 1.0, direction)
    nearest = np.full(direction.shape[:2], np.inf)
    for x1, y1, x2, y2 in boxes:
        lower, upper = np.array((x1, y1)), np.array((x2, y2))
        outside = ((origin < lower) | (origin > upper)) & parallel
        first, second = (lower - origin) / divisor, (upper - origin) / divisor
        entry = np.maximum(0.0, np.where(parallel, -np.inf, np.minimum(first, second)).max(axis=-1))
        exit_range = np.where(parallel, np.inf, np.maximum(first, second)).min(axis=-1)
        nearest = np.minimum(nearest, np.where((entry <= exit_range) & ~outside.any(axis=-1), entry, np.inf))
    hits = nearest <= RANGE_MAX
    return np.clip(nearest, RANGE_MIN, RANGE_MAX), hits


def ground_truth(boxes):
    coords = ORIGIN + (np.arange(GRID_SIZE) + 0.5) * RESOLUTION
    x, y = np.meshgrid(coords, coords)
    truth = np.zeros(x.shape, dtype=bool)
    for x1, y1, x2, y2 in boxes:
        truth |= (x >= x1) & (x <= x2) & (y >= y1) & (y <= y2)
    return truth


def reconstruct(poses, angles, ranges, hits):
    """Accumulate free ray traversals and occupied endpoints into a grid."""
    heading = poses[:, 2, None] + angles
    direction = np.stack((np.cos(heading), np.sin(heading)), axis=-1)
    ends = poses[:, None, :2] + ranges[..., None] * direction
    occupied_xy = ends + (RESOLUTION * 0.25) * direction
    sample_d = np.arange(0, RANGE_MAX, RESOLUTION / 2)
    samples = poses[:, None, None, :2] + direction[:, :, None, :] * sample_d[None, None, :, None]

    def cells(points):
        return np.floor((points - ORIGIN) / RESOLUTION).astype(np.int32)

    def count(cell, mask):
        mask = mask & ((cell >= 0) & (cell < GRID_SIZE)).all(axis=-1)
        x, y = cell[mask].T
        return np.bincount(y * GRID_SIZE + x, minlength=GRID_SIZE**2).reshape(GRID_SIZE, GRID_SIZE)

    free_cells = cells(samples)
    distinct = np.ones(free_cells.shape[:-1], dtype=bool)
    distinct[..., 1:] = np.any(free_cells[..., 1:, :] != free_cells[..., :-1, :], axis=-1)
    # Leave a one-cell band ahead of each hit unmarked by that same ray.
    free_counts = count(free_cells, distinct & (sample_d < (ranges - hits * RESOLUTION)[..., None]))
    hits_count = count(cells(occupied_xy), hits)
    grid = np.full(free_counts.shape, -1, dtype=np.int8)
    grid[free_counts > 0] = 0
    grid[(hits_count > 0) & (3 * hits_count >= free_counts)] = 1
    return grid, ends


def scores(grid, truth, position_error, heading_error, endpoints, ideal, hits):
    occupied = grid == 1
    known = grid != -1
    return dict(zip(METRICS, (
        np.sqrt(np.mean(np.sum(position_error**2, axis=1))),
        np.rad2deg(np.sqrt(np.mean(heading_error**2))),
        np.sqrt(np.mean(np.sum((endpoints[hits] - ideal[hits])**2, axis=1))),
        100 * known.mean(),
        100 * np.count_nonzero((occupied != truth) & known) / known.sum(),
        100 * np.count_nonzero(occupied & truth) / np.count_nonzero(occupied | truth),
    )))


def write_map(path, grid):
    colors = np.array([205, 254, 0], dtype=np.uint8)
    height, width = grid.shape
    path.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + colors[grid[::-1] + 1].tobytes())


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run(trace, output):
    output.mkdir(parents=True, exist_ok=True)
    poses = read_trajectory(trace)
    _, boxes = read_world(WORLD)
    angles = ANGLE_MIN + np.arange(0, RAY_COUNT, 4) * ANGLE_STEP
    clean, hits = ideal_ranges(poses, angles, boxes)
    truth = ground_truth(boxes)
    ideal_grid, ideal_ends = reconstruct(poses, angles, clean, hits)
    write_map(output / 'geometry_truth.pgm', truth.astype(np.int8))
    rows = []
    for seed in range(TRIALS):
        rng = np.random.default_rng(seed)
        position = np.vstack((np.zeros((1, 2)), rng.normal(0, POSITION_STEP_M, (len(poses) - 1, 2)).cumsum(axis=0)))
        heading = np.r_[0.0, rng.normal(0, HEADING_STEP_RAD, len(poses) - 1).cumsum()]
        noisy = np.where(hits, np.clip(clean + rng.normal(0, RANGE_SIGMA_M, clean.shape), RANGE_MIN, RANGE_MAX), clean)
        for condition, (xy_on, yaw_on, lidar_on) in CONDITIONS.items():
            xy_error = position * xy_on
            yaw_error = heading * yaw_on
            if condition == 'ideal':
                grid, ends = ideal_grid, ideal_ends
            else:
                estimated = poses + np.column_stack((xy_error, yaw_error))
                grid, ends = reconstruct(estimated, angles, noisy if lidar_on else clean, hits)
            rows.append({'condition': condition, 'seed': seed,
                         **scores(grid, truth, xy_error, yaw_error, ends, ideal_ends, hits)})
            if seed == 0:
                write_map(output / f'{condition}_seed0.pgm', grid)
    write_csv(output / 'trials.csv', rows)

    summary = []
    for condition in CONDITIONS:
        trials = [row for row in rows if row['condition'] == condition]
        summary.append({'condition': condition, 'runs': len(trials), **{
            f'{metric}_{stat}': f'{value:.8f}'
            for metric in METRICS
            for stat, value in (('mean', np.mean([row[metric] for row in trials])),
                                ('sd', np.std([row[metric] for row in trials], ddof=1)))
        }})
    write_csv(output / 'summary.csv', summary)
    metadata = {'trace_sha256': hashlib.sha256(trace.read_bytes()).hexdigest(),
                'sdf_sha256': hashlib.sha256(WORLD.read_bytes()).hexdigest(),
                'scan_count': len(poses), 'nominal_scan_period_s': 0.5, 'rays_per_scan': len(angles),
                'map_origin_xy_m': [ORIGIN, ORIGIN], 'map_shape_cells': [GRID_SIZE, GRID_SIZE],
                'map_resolution_m': RESOLUTION, 'seeds': list(range(TRIALS)),
                'position_increment_sigma_per_axis_m': POSITION_STEP_M,
                'heading_increment_sigma_rad': HEADING_STEP_RAD, 'range_noise_sigma_m': RANGE_SIGMA_M}
    (output / 'experiment.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.trace, args.output)
    print(f'Saved paired results for {TRIALS} seeds to {args.output}')


if __name__ == '__main__':
    main()
