"""Summarise compact inspection runs from the simulator's own record of the robot path.

The mission's distance_estimated_m adds up every change of the estimated pose, so
localisation jitter counts as travel. Here distance comes from the ground-truth log.

    python scripts/summarise_inspection_runs.py RUN_FOLDER [RUN_FOLDER ...] [--csv out.csv]
"""
import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

FIELDS = ['layout', 'seed', 'strategy', 'state', 'true_distance_m', 'logged_distance_m', 'elapsed_s',
          'time_to_all_hotspots_s', 'turning_on_spot_s', 'visited', 'abandoned', 'recall', 'collisions']


def true_path(folder):
    """Times and poses from the newest ground-truth log in a run folder."""
    logs = sorted(Path(folder, 'logs').glob('ground_truth_*.jsonl'))
    if not logs:
        return []
    rows = []
    with logs[-1].open(encoding='utf-8', errors='replace') as handle:
        for line in handle:
            if '"sample"' not in line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            pose = record.get('true_pose')
            if pose:
                rows.append((record['simulation_time_s'], pose['x_m'], pose['y_m'], pose['theta_rad']))
    return rows


def distance(rows):
    return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(rows[:-1], rows[1:]))


def turning_on_spot(rows, window=4, still_m_s=0.03, turn_rad_s=0.08):
    """Seconds spent rotating while the robot is not moving forward."""
    total = 0.0
    for a, b in zip(rows[:-window], rows[window:]):
        dt = b[0] - a[0]
        if dt <= 0:
            continue
        speed = math.hypot(b[1] - a[1], b[2] - a[2]) / dt
        turn = abs(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))) / dt
        if speed < still_m_s and turn > turn_rad_s:
            total += dt / window
    return total


def time_to_all_hotspots(metrics):
    return next((point['time_s'] for point in metrics.get('recall_curve', []) if point['recall'] >= 1.0), None)


def summarise(folder):
    folder = Path(folder)
    rows = []
    for pair in json.loads((folder / 'results.json').read_text(encoding='utf-8'))['pairs']:
        for run in pair.get('policies', []):
            metrics = run.get('metrics') or {}
            path = true_path(folder / f"layout_{pair['layout']}_seed_{pair['seed']}" / run['strategy'])
            rows.append({'layout': pair['layout'], 'seed': pair['seed'], 'strategy': run['strategy'],
                         'state': run.get('state'),
                         'true_distance_m': round(distance(path), 2) if path else None,
                         'logged_distance_m': run.get('distance_estimated_m'),
                         'elapsed_s': run.get('elapsed_s'),
                         'time_to_all_hotspots_s': time_to_all_hotspots(metrics),
                         'turning_on_spot_s': round(turning_on_spot(path), 1) if path else None,
                         'visited': run.get('visited'), 'abandoned': len(run.get('abandoned_cells', [])),
                         'recall': metrics.get('hotspot_recall'), 'collisions': metrics.get('collisions')})
    return rows


def by_strategy(rows):
    """Mean of each number over the layout/seed cases that every strategy completed."""
    done = [row for row in rows if row['state'] == 'complete']
    strategies = sorted({row['strategy'] for row in done})
    cases = [case for case in sorted({(row['layout'], row['seed']) for row in done})
             if all(any((r['layout'], r['seed'], r['strategy']) == (*case, s) for r in done) for s in strategies)]
    out = {}
    for strategy in strategies:
        chosen = [row for row in done if row['strategy'] == strategy and (row['layout'], row['seed']) in cases]
        out[strategy] = {'cases': len(chosen)}
        for key in ('true_distance_m', 'elapsed_s', 'time_to_all_hotspots_s', 'turning_on_spot_s'):
            values = [row[key] for row in chosen if row[key] is not None]
            out[strategy][key] = round(statistics.mean(values), 1) if values else None
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('folders', nargs='+', type=Path)
    parser.add_argument('--csv', type=Path)
    args = parser.parse_args()
    rows = [row for folder in args.folders for row in summarise(folder)]
    rows.sort(key=lambda row: (row['layout'], row['seed'], row['strategy']))
    print(' '.join(f'{name[:14]:>14}' for name in FIELDS))
    for row in rows:
        print(' '.join(f'{("-" if row[name] is None else round(row[name], 1) if isinstance(row[name], float) else row[name])!s:>14}'
                       for name in FIELDS))
    print(json.dumps(by_strategy(rows), indent=2))
    if args.csv:
        with args.csv.open('w', newline='', encoding='utf-8') as handle:
            writer = csv.DictWriter(handle, FIELDS)
            writer.writeheader()
            writer.writerows(rows)


if __name__ == '__main__':
    sys.exit(main())
