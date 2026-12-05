"""How well does the inspection grid cover the five-room layouts?

For every completed run we take the points where the robot actually stopped
and read the temperature (true positions from the ground-truth log). We then
drop many random single hotspots into the same rooms, with the generator and
settings the experiments use, and work out the chance that at least one of
those points gives three readings all >= 25 C (the confirmation rule).

Run from the repository root:

    python tools/five_room_coverage.py RESULTS_JSON RUN_FOLDER [OUT_JSON]
"""
import bisect, glob, json, math, sys
from pathlib import Path
from statistics import NormalDist
import numpy as np

repo = Path(__file__).resolve().parents[1]
results_path, run_root = Path(sys.argv[1]), Path(sys.argv[2])
out_path = sys.argv[3] if len(sys.argv) > 3 else None
sys.path[:0] = [str(repo), str(repo / 'scripts')]
from five_room_layouts import five_room_layout
from simulated_sensors.hotspot_generator import generate_hotspots

BASE, THRESHOLD, REPEATS = 20.0, 25.0, 3
NOISES = (0.1, 0.3, 0.5)
TRIAL_SEEDS = range(10000, 11000)   # kept apart from the experiment seeds (1000+seed)
PHI = NormalDist().cdf


def hotspot_settings(geometry):
    bounds = {r['code']: [r['bounds']] for r in geometry['rooms']}
    return {'rooms_in_use': list(bounds), 'rooms': bounds,
            'obstacles': [b['bounds'] for b in geometry['boxes']], 'margin_m': .4,
            'count_min': 1, 'count_max': 1, 'min_separation_m': 1.5,
            'peak_rise_c': 8, 'radius_m': .6}


def true_points(policy, pair_dir):
    files = glob.glob(str(pair_dir / policy['strategy'] / 'logs' / 'ground_truth_*.jsonl'))
    if not files:
        return None
    times, xy = [], []
    for line in open(files[0]):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if r.get('type') == 'sample':
            times.append(r['simulation_time_s'])
            xy.append((r['true_pose']['x_m'], r['true_pose']['y_m']))
    pts = []
    for s in policy['samples']:
        i = min(bisect.bisect_left(times, s['time_s']), len(times) - 1)
        pts.append(xy[i])
    return np.array(pts)


def detection(points, spot, noise):
    d2 = ((points - [spot['x_m'], spot['y_m']]) ** 2).sum(1)
    temp = BASE + spot['peak_rise_c'] * np.exp(-d2 / (2 * spot['radius_m'] ** 2))
    p = np.array([PHI((t - THRESHOLD) / noise) ** REPEATS for t in temp])
    return 1 - np.prod(1 - p), math.sqrt(d2.min()), temp.max()


results = json.load(open(results_path))
report = {'runs': [], 'per_layout': {}}
for pair in results['pairs']:
    layout, seed = pair['layout'], pair['seed']
    geometry = five_room_layout(layout)
    spots = [generate_hotspots(hotspot_settings(geometry), s)[0] for s in TRIAL_SEEDS]
    pair_dir = run_root / f'layout_{layout}_seed_{seed}'
    # Every strategy gets the same candidate cells; use the first complete run.
    policy = next((p for p in pair['policies'] if p['state'] == 'complete'), None)
    pts = true_points(policy, pair_dir) if policy else None
    if pts is None:
        print(f'layout {layout} seed {seed}: no complete run with a ground-truth log, skipped')
        continue
    row = {'layout': layout, 'seed': seed, 'strategy_used': policy['strategy'],
           'stops': len(pts)}
    near, tmax = [], []
    for noise in NOISES:
        probs = []
        for spot in spots:
            p, dmin, t = detection(pts, spot, noise)
            probs.append(p)
            if noise == NOISES[0]:
                near.append(dmin); tmax.append(t)
        probs = np.array(probs)
        row[f'mean_p_noise_{noise}'] = float(probs.mean())
        row[f'share_p_ge_0.95_noise_{noise}'] = float((probs >= .95).mean())
        row[f'share_p_lt_0.5_noise_{noise}'] = float((probs < .5).mean())
    near, tmax = np.array(near), np.array(tmax)
    row['nearest_stop_median_m'] = float(np.median(near))
    row['nearest_stop_p95_m'] = float(np.percentile(near, 95))
    row['nearest_stop_max_m'] = float(near.max())
    row['share_true_peak_below_threshold'] = float((tmax < THRESHOLD).mean())
    report['runs'].append(row)
    print(f"layout {layout} seed {seed} ({policy['strategy']}, {len(pts)} stops): "
          + ', '.join(f"sd {n}: {row[f'mean_p_noise_{n}']:.3f}" for n in NOISES)
          + f"; nearest stop median {row['nearest_stop_median_m']:.2f} m, max {row['nearest_stop_max_m']:.2f} m"
          + f"; no stop reaches 25 C for {row['share_true_peak_below_threshold']:.1%}")

for layout in sorted({r['layout'] for r in report['runs']}):
    rows = [r for r in report['runs'] if r['layout'] == layout]
    summary = {'seeds': [r['seed'] for r in rows]}
    for key in rows[0]:
        if key.startswith(('mean_p', 'share', 'nearest')):
            summary[key] = float(np.mean([r[key] for r in rows]))
    report['per_layout'][layout] = summary
    print(f"layout {layout} mean over {len(rows)} seeds: "
          + ', '.join(f"sd {n}: {summary[f'mean_p_noise_{n}']:.3f}" for n in NOISES)
          + f"; no stop reaches 25 C for {summary['share_true_peak_below_threshold']:.1%}")
if out_path:
    json.dump(report, open(out_path, 'w'), indent=1)
