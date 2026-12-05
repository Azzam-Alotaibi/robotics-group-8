"""Score a factory run's confirmed hotspots against the true field (offline, truth used only here)."""
import json, sys, math, glob
from pathlib import Path
run = Path(sys.argv[1]); sys.path.insert(0, str(run))
from temperature_mapping.evaluate import load_field, hot_radius
name = 'experiment_field.json' if (run / 'config/experiment_field.json').exists() else 'temperature_field.json'
field = load_field(run / 'config' / name)
final = sorted(glob.glob(str(run / 'logs/inspection_*.json')), key=lambda p: int(p.rsplit('_', 1)[1][:-5]))[-1]
ins = json.loads(Path(final).read_text())
gt = next(json.loads(l) for l in open(next(run.glob('logs/ground_truth_*.jsonl'))) if '"sample"' in l)['true_pose']
x0, y0, th0 = gt['x_m'], gt['y_m'], gt.get('theta_rad', gt.get('yaw_rad', 0.0))
c, s_ = math.cos(-th0), math.sin(-th0)
def to_map(x, y):
    dx, dy = x - x0, y - y0
    return c * dx - s_ * dy, s_ * dx + c * dy
true = [(*to_map(h['x_m'], h['y_m']), hot_radius(field, h)) for h in field['hotspots']]
out = dict(strategy=ins['strategy'], true_hotspots=[[round(x, 2), round(y, 2), round(r, 2)] for x, y, r in true],
           refine_rounds_used=ins.get('refine_rounds_used'), refinement_cells=len(ins.get('refinement_cells') or []),
           estimated_distance_m=round(ins['distance_estimated_m'], 1), matches=[])
hit, fp = set(), 0
for h in ins['hotspots']:
    x, y = h['position_m']
    d = [math.hypot(x - tx, y - ty) - tr for tx, ty, tr in true]
    j = min(range(len(d)), key=d.__getitem__)
    ok = d[j] <= 0.35
    out['matches'].append(dict(reported=[round(x, 2), round(y, 2)], nearest_true=j, dist_outside_hot_region_m=round(max(d[j], 0), 2), match=ok))
    if ok: hit.add(j)
    else: fp += 1
out.update(recall=f'{len(hit)}/{len(true)}', false_positive_clusters=fp)
print(json.dumps(out, indent=1))
