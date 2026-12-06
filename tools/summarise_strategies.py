"""Tables, paired tests and figures for the uniform / adaptive / route comparison.

Usage: python tools/summarise_strategies.py OUT_DIR results.json [results.json ...]

Each results.json is one run of scripts/run_inspection_experiments.py. A pair
is one (layout, seed): every strategy in it shares the map, hotspots and
noise, so strategies are compared within pairs.
"""
import csv, itertools, json, math, sys
from pathlib import Path
import numpy as np
from scipy import stats
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ORDER = ['uniform', 'adaptive', 'route']
COLOURS = {'uniform': '#257de0', 'adaptive': '#f47230', 'route': '#00b894'}
STYLES = {'uniform': '-', 'adaptive': '--', 'route': ':'}

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
pairs = []
for path in sys.argv[2:]:
    pairs += json.load(open(path))['pairs']
seen = set()
for p in pairs:
    key = (p['layout'], p['seed'])
    if key in seen:
        sys.exit(f'layout {key[0]} seed {key[1]} appears twice')
    seen.add(key)

rows = []
for p in pairs:
    for x in p['policies']:
        m = x.get('metrics') or {}
        rows.append({'layout': p['layout'], 'seed': p['seed'], 'hotspots': p['hotspot_count'],
                     'thermo_noise_c': p['temperature_noise_c'], 'strategy': x['strategy'],
                     'state': x['state'], 'complete': x['state'] == 'complete',
                     'distance_m': x.get('distance_estimated_m'), 'time_s': x.get('elapsed_s'),
                     'regions': m.get('accessible_hotspot_regions'), 'matched': m.get('matched_regions'),
                     'recall': m.get('hotspot_recall'), 'false_positives': m.get('false_positive_clusters'),
                     'true_return_error_m': m.get('true_return_error_m'),
                     'return_success': m.get('return_success'), 'collisions': m.get('collisions'),
                     'curve': m.get('recall_curve', [])})
for r in rows:
    if isinstance(r['regions'], list):
        r['regions'] = len(r['regions'])

with open(out / 'runs.csv', 'w', newline='') as f:
    keys = [k for k in rows[0] if k != 'curve']
    w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
    for r in rows:
        w.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k != 'curve'})


def wilson(k, n, z=1.96):
    if n == 0:
        return float('nan'), float('nan')
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def bootstrap_ci(diffs, reps=10000, seed=0):
    rng = np.random.default_rng(seed)
    means = rng.choice(diffs, (reps, len(diffs))).mean(1)
    return np.percentile(means, [2.5, 97.5])


lines = [f'Pairs: {len(pairs)} ({", ".join(f"L{l}s{s}" for l, s in sorted(seen))})', '']
lines += ['| strategy | runs | completed | distance (m) | time (s) | recall (matched/regions) | 95% CI | FP | returns < 0.35 m | collisions |',
          '|---|---|---|---|---|---|---|---|---|---|']
by = {s: [r for r in rows if r['strategy'] == s] for s in ORDER}
for s in ORDER:
    r = by[s]
    if not r:
        continue
    done = [x for x in r if x['complete']]
    d = np.array([x['distance_m'] for x in done]); t = np.array([x['time_s'] for x in done])
    measured = [x for x in r if x['regions'] is not None]
    k = sum(x['matched'] for x in measured); n = sum(x['regions'] for x in measured)
    lo, hi = wilson(k, n)
    recall = f'{k/n:.3f} ({k}/{n})' if n else 'n/a'
    lines.append(f"| {s} | {len(r)} | {len(done)} | {d.mean():.1f} ± {d.std(ddof=1):.1f} | {t.mean():.0f} ± {t.std(ddof=1):.0f} "
                 f"| {recall} | {lo:.2f}-{hi:.2f} | {sum(x['false_positives'] for x in measured)} "
                 f"| {sum(bool(x['return_success']) for x in r)}/{len(r)} | {sum(x['collisions'] for x in measured)} |")
lines += ['', 'Distance and time use completed runs only. Recall, false positives and collisions use runs with recorded metrics.', '',
          'Paired differences (first minus second, pairs where both completed):', '',
          '| comparison | measure | pairs | mean diff | 95% bootstrap CI | Wilcoxon p | first lower in |',
          '|---|---|---|---|---|---|---|']
index = {(r['layout'], r['seed'], r['strategy']): r for r in rows}
for a, b in itertools.combinations(ORDER, 2):
    common = [(l, s) for l, s in sorted(seen) if (l, s, a) in index and (l, s, b) in index
              and index[l, s, a]['complete'] and index[l, s, b]['complete']]
    if len(common) < 2:
        continue
    for measure in ('distance_m', 'time_s'):
        diffs = np.array([index[l, s, a][measure] - index[l, s, b][measure] for l, s in common])
        lo, hi = bootstrap_ci(diffs)
        p = stats.wilcoxon(diffs).pvalue if np.any(diffs != 0) else 1.0
        lines.append(f'| {a} vs {b} | {measure} | {len(common)} | {diffs.mean():.1f} | {lo:.1f} to {hi:.1f} '
                     f'| {p:.3g} | {int((diffs < 0).sum())}/{len(common)} |')
    k = [index[l, s, a]['matched'] - index[l, s, b]['matched'] for l, s in common]
    lines.append(f'| {a} vs {b} | matched regions | {len(common)} | {np.mean(k):.2f} | - | - | '
                 f'{a} more in {sum(x > 0 for x in k)}, fewer in {sum(x < 0 for x in k)} |')
(out / 'summary.md').write_text('\n'.join(lines) + '\n')
print('\n'.join(lines))

# Recall against distance travelled, averaged over pairs. A run's curve is
# a step function; after its last point it stays at its final recall.
grid = np.linspace(0, max(r['distance_m'] for r in rows if r['distance_m'] is not None), 300)
plt.rcParams.update({'font.size': 8, 'axes.spines.top': False, 'axes.spines.right': False})
fig, ax = plt.subplots(figsize=(3.5, 2.4), dpi=300)
for s in ORDER:
    curves = []
    for r in by[s]:
        if not r['regions']:
            continue
        xs = [0.0] + [c['distance_m'] for c in r['curve']]
        ys = [0.0] + [c['recall'] for c in r['curve']]
        idx = np.searchsorted(xs, grid, side='right') - 1
        curves.append(np.array(ys)[idx])
    if not curves:
        continue
    mean = np.mean(curves, 0)
    ax.plot(grid, mean, STYLES[s], color=COLOURS[s], lw=1.6, label=s)
ax.set_xlabel('Distance travelled during inspection (m)')
ax.set_ylabel('Mean hotspot recall')
ax.set_ylim(0, 1.02); ax.set_xlim(0, grid[-1])
ax.grid(axis='y', color='#e5e5e5', lw=0.6)
ax.legend(frameon=False, loc='lower right', fontsize=7)
fig.tight_layout(); fig.savefig(out / 'recall_vs_distance.png'); plt.close(fig)

# Distance and time per pair, one line per pair joining its strategies.
fig, axes = plt.subplots(1, 2, figsize=(3.5, 2.2), dpi=300)
for ax, measure, label in zip(axes, ('distance_m', 'time_s'), ('Distance (m)', 'Time (s)')):
    for l, s in sorted(seen):
        ys = [index[l, s, k][measure] if (l, s, k) in index and index[l, s, k]['complete'] else np.nan for k in ORDER]
        ax.plot(range(3), ys, color='#c8c8c8', lw=0.7, zorder=1)
    for i, k in enumerate(ORDER):
        ys = [r[measure] for r in by[k] if r['complete']]
        ax.scatter([i] * len(ys), ys, s=10, color=COLOURS[k], zorder=2, edgecolor='white', linewidth=0.4)
        ax.hlines(np.mean(ys), i - .25, i + .25, color='#333333', lw=1.2, zorder=3)
    ax.set_xticks(range(3), ORDER, fontsize=6.5, rotation=25)
    ax.set_xlim(-.5, 2.5); ax.set_ylabel(label)
    ax.grid(axis='y', color='#e5e5e5', lw=0.6)
fig.tight_layout(); fig.savefig(out / 'distance_time_pairs.png'); plt.close(fig)
print('written to', out)
