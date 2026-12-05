"""Match the hotspots reported in the five layout_a field runs to the true ones.

Run from the repository root:
    python results/report/factory_layout_a/check_hotspots.py
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from simulated_sensors.hotspot_generator import generate_hotspots

HERE = Path(__file__).resolve().parent
config = json.loads((ROOT / 'config/factory_layouts/layout_a/temperature_field.json').read_text(encoding='utf-8'))
runs = [('field_fixed', None), ('field_s1', 1), ('field_s2', 2), ('field_s3', 3), ('field_s4', 4)]

worst = 0.0
total_true = 0
for folder, seed in runs:
    # the fixed run uses the committed hotspots, the others draw them from hotspot_seed
    truth = config['hotspots'] if seed is None else generate_hotspots(config['random_hotspots'], seed)
    # reported positions are in the map frame, which starts at the robot's home pose (heading 0)
    home = json.loads((HERE / folder / 'from_map.json').read_text(encoding='utf-8'))['home_world_m']
    reported = json.loads((HERE / folder / 'inspection.json').read_text(encoding='utf-8'))['hotspots']
    reported = [(h['position_m'][0] + home[0], h['position_m'][1] + home[1]) for h in reported]
    matched = set()
    print(f'{folder}: {len(truth)} true, {len(reported)} reported')
    for spot in truth:
        dist, index = min((math.dist((spot['x_m'], spot['y_m']), p), i) for i, p in enumerate(reported))
        matched.add(index)
        worst = max(worst, dist)
        print(f"  true ({spot['x_m']:.2f}, {spot['y_m']:.2f})  reported ({reported[index][0]:.2f}, "
              f"{reported[index][1]:.2f})  {dist:.2f} m")
    total_true += len(truth)
    print(f'  unmatched reports: {len(reported) - len(matched)}')
print(f'{total_true} true hotspots, largest distance {worst:.2f} m')
