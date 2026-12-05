"""Summarise a real factory run without confusing partial exploration with success."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.metrics import position_rmse
from integration.mission_lifecycle import mission_checkpoint_key, terminal_mission


def rows(path):
    with path.open(encoding='utf-8') as source:
        for line in source:
            try: yield json.loads(line)
            except json.JSONDecodeError: continue


def unavailable(run,output,reason):
    termination={name:json.loads((run/name).read_text()) for name in
                 ('observer_result.json','launcher_outcome.json') if (run/name).exists()}
    result={'scope':'Single attempted Webots run; scene defined by the pinned inputs','state':'no_result','reason':reason,
            'true_return_error_m':None,'physical_return_success':None,
            'termination':termination,'collisions':None,'mapping_position_rmse_m':None,
            'inspection_position_rmse_m':None,'true_distance_travelled_m':None,
            'note':'Missing observations are unknown; this attempt is not accepted.'}
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2),encoding='utf-8')
    return result


def report(run,output):
    logs = run / 'logs'
    robot_files = list(logs.glob('robot_data_*.jsonl'))
    truth_files = list(logs.glob('ground_truth_*.jsonl'))
    if len(robot_files) != 1 or len(truth_files) != 1:
        return unavailable(run, output, 'missing_or_ambiguous_recordings')
    robot_file, truth_file = robot_files[0], truth_files[0]
    run_id = robot_file.stem.removeprefix('robot_data_')
    # save_mission writes inspection_<run id>_<simulation time in ms>.json.
    missions_by_time = {}
    for path in logs.glob(f'inspection_{run_id}_*.json'):
        _, end_ms = mission_checkpoint_key(path)
        missions_by_time[end_ms] = json.loads(path.read_text())
    missions = [missions_by_time[t] for t in sorted(missions_by_time)]
    for mission in missions:
        mission.update(true_return_error_m=None, physical_return_success=None)
    samples=[];events=[];doors=set();entered=set()
    for row in rows(robot_file):
        if row['type']=='sample':
            samples.append({k:row.get(k) for k in ('simulation_time_s','pose_estimate','guard_state',
                                                  'exploration_state','inspection_state')})
        elif row['type']=='perception':
            if row.get('door_room'): doors.add(row['door_room'])
            if row.get('entered'): entered.add(row['entered'])
        elif row['type']!='metadata':events.append(row)
    if not samples:
        return unavailable(run, output, 'no_controller_samples')
    # A checkpoint restart starts at the end of mapping, away from the entrance.
    first_mode = next((r['pose_estimate']['mode'] for r in samples
                       if (r['pose_estimate'] or {}).get('mode')), None)
    truth=[];last_truth=None;origin=None
    for row in rows(truth_file):
        if row['type']!='sample':continue
        if last_truth is None:
            entrance = (row['true_pose']['x_m'], row['true_pose']['y_m'])
        mission = missions_by_time.get(int(row['simulation_time_s'] * 1000))
        if mission is not None and first_mode == 'mapping' and terminal_mission(mission):
            pose = row['true_pose']
            distance = math.dist(entrance, (pose['x_m'], pose['y_m']))
            mission['true_return_error_m'] = distance
            mission['physical_return_success'] = mission['state'] == 'complete' and distance < 0.35
        last_truth=row
        if origin is None and row['simulation_time_s']>=samples[0]['simulation_time_s']:
            p=row['true_pose'];origin=[p['x_m'],p['y_m'],p['theta_rad']]
        if not truth or row['simulation_time_s']-truth[-1]['simulation_time_s']>=.128-1e-8:
            truth.append(row)
    if not truth or origin is None:
        return unavailable(run, output, 'no_overlapping_physical_samples')
    phases={mode:[r for r in samples if (r.get('pose_estimate') or {}).get('mode')==mode]
            for mode in ('mapping','localising')}
    exploration=[json.loads(p.read_text()) for p in logs.glob(f'exploration_{run_id}.json')]
    true_xy=np.array([[r['true_pose']['x_m'],r['true_pose']['y_m']] for r in truth])
    state = 'not_finished'
    if missions and terminal_mission(missions[-1]):
        # A failed recovery is terminal even though the saved mission remains
        # paused_localisation. A recoverable pause remains not_finished.
        state = ('incomplete' if missions[-1]['state'] == 'paused_localisation'
                 else missions[-1]['state'])
    elif exploration and exploration[-1]['state'] == 'incomplete':
        state = 'incomplete'
    fingerprint={p.relative_to(run).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
                 for sub in ('integration','slam','localisation','perception','config','controllers')
                 for p in (run/sub).rglob('*') if p.suffix in ('.py','.json')}
    original=run/'controllers/robot_interface/implementation.txt'
    if original.exists():
        fingerprint['controllers/robot_interface/robot_interface.py']=hashlib.sha256(original.read_bytes()).hexdigest()
    termination={}
    for filename in ('observer_result.json','launcher_outcome.json'):
        if (run/filename).exists():termination[filename]=json.loads((run/filename).read_text())
    result={'scope':'Single observed Webots run; coverage is limited to the pinned scene and recorded trajectory',
            'state':state,'termination':termination,'last_simulation_time_s':samples[-1]['simulation_time_s'],
            'exploration':exploration,'inspection_outcomes':missions,
            'true_return_error_m':missions[-1]['true_return_error_m'] if missions else None,
            'physical_return_success':missions[-1]['physical_return_success'] if missions else None,
            'observed_door_rooms':sorted(doors),'entered_marked_rooms':sorted(entered),
            'world_trajectory_bounds_m':{'minimum':true_xy.min(axis=0).tolist(),
                                         'maximum':true_xy.max(axis=0).tolist()},
            'collisions':last_truth.get('collision_events'),
            'mapping_position_rmse_m':position_rmse(phases['mapping'],truth,origin),
            'inspection_position_rmse_m':position_rmse(phases['localising'],truth,origin),
            'true_distance_travelled_m':float(np.linalg.norm(np.diff(true_xy,axis=0),axis=1).sum()),
            'events':events[-30:],'source_manifest':fingerprint,
            'note':'State records the controller outcome. Physical return compares the observed mission-end position '
                   'with the mapping start. A null return metric indicates missing evidence. '
                   'Trajectory bounds and observed rooms do not certify full floor coverage.'}
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2),encoding='utf-8')
    return {k:v for k,v in result.items() if k not in ('source_manifest','events','exploration','inspection_outcomes')}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();print(json.dumps(report(args.run,args.output),indent=2))
