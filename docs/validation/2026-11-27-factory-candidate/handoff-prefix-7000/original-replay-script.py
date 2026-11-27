"""Stress the frozen-map entrance check offline; never touch the live robot."""
from pathlib import Path
import hashlib
import json
import os
import sys
import time

for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[name] = '1'
import numpy as np

work = Path(__file__).resolve().parent
source = work / 'nov26_factory_signed_source'
run = work / 'nov27_full_factory_signed_fresh'
sys.path.insert(0, str(source))
from integration.pose_pipeline import PosePipeline
from integration.inspection import InspectionMission

gate = json.loads((work / 'nov26_factory_signed_gate.json').read_text())
for name, expected in gate['runtime'].items():
    value = (source / name).read_text(encoding='utf-8-sig').replace('\r\n', '\n').encode()
    assert hashlib.sha256(value).hexdigest() == expected, name
cut = float(sys.argv[1]) if len(sys.argv) > 1 else 7000.
out = work / f'nov27_factory_partial_handoff_{int(cut)}'
assert not out.exists(), out
config = json.loads((run / 'config/inspection_factory.json').read_text())
count = 0
maximum_difference = 0.
started = time.monotonic()
with next((run / 'logs').glob('robot_data_*.jsonl')).open() as stream:
    meta = json.loads(next(stream))
    pipeline = PosePipeline(meta, config)
    for line in stream:
        try:
            row = json.loads(line)
        except ValueError:
            break
        if row['type'] != 'sample':
            continue
        t = row['simulation_time_s']
        if t > cut:
            break
        odo = row['odometry']
        pipeline.update(row['lidar_ranges_m'], [odo[k] for k in ('x_m', 'y_m', 'theta_rad')], t,
                        safety_ranges=row.get('safety_lidar_ranges_m'))
        logged = row['pose_estimate']['pose']
        difference = float(np.linalg.norm(pipeline.pose - np.array(
            [logged[k] for k in ('x_m', 'y_m', 'theta_rad')])))
        maximum_difference = max(maximum_difference, difference)
        count += 1
        if count % 10000 == 0:
            print(json.dumps({'samples': count, 'time_s': t,
                              'max_difference': maximum_difference}), flush=True)
result = {'scope': 'Offline prefix only; not a physical stopped handoff or completed mission',
          'cut_s': cut, 'samples': count, 'keyframes': len(pipeline.slam.keyframes),
          'max_difference_from_logged_online_pose': maximum_difference}
assert maximum_difference < 1e-9, result
try:
    pipeline.freeze(out)
    mission = InspectionMission(pipeline.navigation_map, pipeline.pose, **config['inspection'])
    home = mission.cell((0., 0.))
    route = mission.plan(mission.home, home, set()) if mission.is_free(home) else []
    result.update(handoff_initialisation_accepted=True,
                  entrance_reachable=bool(route), candidates=len(mission.candidates),
                  final_pose=pipeline.pose.tolist(),
                  entrance_route_cells=len(route))
except (ValueError, RuntimeError, OSError) as error:
    result.update(handoff_initialisation_accepted=False, entrance_reachable=False, error=str(error))
result['elapsed_wall_s'] = time.monotonic() - started
(work / f'nov27_factory_partial_handoff_{int(cut)}_result.json').write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2), flush=True)
raise SystemExit(0 if result.get('entrance_reachable') else 1)
