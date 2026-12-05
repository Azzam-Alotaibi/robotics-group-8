"""How well do the stops of a factory run cover random hotspots?

Takes the true positions where the robot stopped to read (from the
ground-truth log), places random hotspots with the layout's own settings
over many seeds, and works out the chance that at least one stop gives
three readings all above the threshold.

Run from the repository root:

    python tools/factory_coverage.py RUN_FOLDER [OUT_JSON]
"""
import bisect, glob, json, sys
from pathlib import Path
from statistics import NormalDist
import numpy as np

repo = Path(__file__).resolve().parents[1]
run = Path(sys.argv[1])
out_path = sys.argv[2] if len(sys.argv) > 2 else None
sys.path.insert(0, str(repo))
from simulated_sensors.hotspot_generator import generate_hotspots

G = []
for line in open(glob.glob(str(run / 'logs' / 'ground_truth_*.jsonl'))[0]):
    try:
        r = json.loads(line)
    except ValueError:
        continue
    if r.get('type') == 'sample':
        q = r['true_pose']
        G.append((r['simulation_time_s'], q['x_m'], q['y_m']))
T = [g[0] for g in G]
inspection = json.load(open(sorted(glob.glob(str(run / 'logs' / 'inspection_*.json')))[-1]))
pts = []
for s in inspection['samples']:
    i = min(bisect.bisect_left(T, s['time_s']), len(T) - 1)
    pts.append((G[i][1], G[i][2]))
pts = np.array(pts)

cfg = json.load(open(repo / 'config' / 'factory_layouts' / 'layout1' / 'temperature_field.json'))
settings, sd = cfg['random_hotspots'], cfg['sensor_noise_c']
base, threshold = cfg['base_temperature_c'], cfg['threshold_c']
phi = NormalDist().cdf


def detect_prob(h):
    d2 = ((pts - [h['x_m'], h['y_m']]) ** 2).sum(1)
    temp = base + h['peak_rise_c'] * np.exp(-d2 / (2 * h['radius_m'] ** 2))
    p = np.array([phi((t - threshold) / sd) ** 3 for t in temp])
    return 1 - np.prod(1 - p), float(np.sqrt(d2.min()))


for h in cfg['hotspots']:
    print('fixed hotspot (%.1f, %.1f): P(detect) %.4f, nearest stop %.2f m' % ((h['x_m'], h['y_m']) + detect_prob(h)))
probs, near = [], []
for seed in range(1000):
    for h in generate_hotspots(settings, seed):
        p, d = detect_prob(h)
        probs.append(p); near.append(d)
probs, near = np.array(probs), np.array(near)
print('stops used: %d' % len(pts))
print('random hotspots: %d over 1000 seeds' % len(probs))
print('mean detection probability %.4f' % probs.mean())
print('share with P >= 0.95: %.4f, P < 0.5: %.4f, minimum %.4f' % ((probs >= .95).mean(), (probs < .5).mean(), probs.min()))
print('nearest stop to a hotspot: median %.2f m, p95 %.2f m, max %.2f m'
      % (np.median(near), np.percentile(near, 95), near.max()))
if out_path:
    json.dump({'probs': probs.tolist(), 'nearest_stop_m': near.tolist()}, open(out_path, 'w'))
