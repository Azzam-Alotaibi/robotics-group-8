"""Draw the true paths of each strategy for one five-room pair.

Usage: python tools/plot_paths.py PAIR_DIR results.json OUT.png
PAIR_DIR is e.g. small_five/layout_0_seed_2 (needs geometry.json and each
strategy's logs/ground_truth_*.jsonl).
"""
import glob, json, sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

ORDER = ['uniform', 'adaptive', 'route']
COLOURS = {'uniform': '#257de0', 'adaptive': '#f47230', 'route': '#00b894'}
pair_dir, results_path, out = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
geometry = json.load(open(pair_dir / 'geometry.json'))
layout, seed = geometry['layout'], int(pair_dir.name.rsplit('_', 1)[1])
pair = next(p for p in json.load(open(results_path))['pairs'] if p['layout'] == layout and p['seed'] == seed)
runs = {x['strategy']: x for x in pair['policies']}


def true_path(strategy):
    files = glob.glob(str(pair_dir / strategy / 'logs' / 'ground_truth_*.jsonl'))
    xs, ys = [], []
    for line in open(files[0]):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if r.get('type') == 'sample':
            xs.append(r['true_pose']['x_m']); ys.append(r['true_pose']['y_m'])
    return xs, ys


plt.rcParams.update({'font.size': 7})
fig, axes = plt.subplots(1, 3, figsize=(7.16, 2.5), dpi=300, sharey=True)
for ax, s in zip(axes, ORDER):
    for b in geometry['boxes']:
        x0, x1, y0, y1 = b['bounds']
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color='#555555', lw=0))
    for r in geometry['rooms']:
        x0, x1, y0, y1 = r['bounds']
        ax.text((x0 + x1) / 2, y1 - .25, r['code'], ha='center', va='top', fontsize=6, color='#777777')
    for h in pair['hotspots']:
        ax.add_patch(Circle((h['x_m'], h['y_m']), 0.58, color='#ec4647', alpha=.18, lw=0))
        ax.plot(h['x_m'], h['y_m'], '+', color='#ec4647', ms=5, mew=1)
    xs, ys = true_path(s)
    ax.plot(xs, ys, color=COLOURS[s], lw=0.7)
    ax.plot(xs[0], ys[0], 'o', color='#333333', ms=3)
    m = runs[s]['metrics']
    ax.set_title(f"{s}: {runs[s]['distance_estimated_m']:.0f} m, {runs[s]['elapsed_s']:.0f} s, "
                 f"recall {m['matched_regions']}/{m['accessible_hotspot_regions'] if isinstance(m['accessible_hotspot_regions'], int) else len(m['accessible_hotspot_regions'])}",
                 fontsize=7)
    x0, x1, y0, y1 = geometry['bounds']
    ax.set_xlim(x0 - .2, x1 + .2); ax.set_ylim(y0 - .2, y1 + .2)
    ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
    for side in ax.spines.values():
        side.set_visible(False)
fig.tight_layout(); fig.savefig(out); print('written', out)
