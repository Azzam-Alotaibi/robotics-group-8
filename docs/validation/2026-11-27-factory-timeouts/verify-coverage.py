"""Reproduce final-candidate coverage proposals offline, without truth feedback."""
from pathlib import Path
from types import SimpleNamespace
import json
import os
import sys
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
import numpy as np
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root/'candidate/source'))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from localisation import GridMap
expected=json.loads((root/'final-candidate-coverage-diagnosis.json').read_text())
value=json.loads(next((root/'cached/logs').glob('mapping_view_*.json')).read_text())
grid=GridMap(value['data'],value['resolution_m'],value['origin_xy_m'])
prior=json.loads((root/'nov27_factory_route_diagnosis.json').read_text())
pose=prior['final_pose'];positions=np.load(root/'diagnostic-online-positions.npy')
nav=InspectionMission(grid,pose,spacing_m=2,radius_m=.32,allow_start_margin=True)
explorer=FrontierExplorer(route_cost_frontiers=True,coverage_clearance_m=.85,full_scan_separation_m=3.)
explorer.navigator=nav
summary=json.loads(next((root/'cached/logs').glob('exploration_*.json')).read_text())
explorer.failed=summary['failed_frontiers']
views=explorer.coverage_viewpoints(SimpleNamespace(graph=SimpleNamespace(poses=positions)),explorer.route_distances(pose))
points=[nav.xy(cell).tolist() for _,cell in views]
assert points==expected['coverage_viewpoints']
# Evaluation assertion only: neither this layout nor these bounds enter the candidate.
layout=json.loads((root/'cached/evaluation/plant_layout.json').read_text())
a,b,c,d=next(r for r in layout['rooms'] if r['code']=='PAL7')['bounds']
ox,oy=layout['robot_start'][:2]
pal=[p for p in points if a+.35<p[0]+ox<b-.35 and c+.35<p[1]+oy<d-.35]
assert pal==expected['pal7_interior_targets'] and pal
print('Final candidate proposes a PAL7 interior viewpoint on the retained failed map; not physical acceptance.')
