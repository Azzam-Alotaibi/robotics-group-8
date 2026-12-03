"""Offline factory mission audit; never give layout or truth to the robot."""
import argparse
from collections import Counter
import hashlib
import gzip
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.mission_lifecycle import mission_checkpoint_key

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def records(path):
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rt', encoding='utf-8') as handle:
        for line in handle:
            yield json.loads(line)


def interior(room, x, y, band=.35):
    a, b, c, d = room['bounds']
    return a + band < x < b - band and c + band < y < d - band


def expected_room(rooms, x, y):
    """Exclude boundaries and resolve contained rooms such as SEC inside W05."""
    inside = []
    for room in rooms:
        a,b,c,d=room['bounds']
        if a-.35 < x < b+.35 and c-.35 < y < d+.35:
            if not interior(room,x,y): return None,True
            inside.append(room)
    if not inside: return None,False
    inner=[]
    for room in inside:
        a,b,c,d=room['bounds']
        if all(a>=u and b<=v and c>=w and d<=z for u,v,w,z in (r['bounds'] for r in inside)):
            inner.append(room['code'])
    return (inner[0],False) if len(inner)==1 else (None,True)


def mission_checks(mission, grid):
    if mission is None or grid is None:
        return {'mission_complete': False, 'mandatory_samples_complete': False,
                'valid_three_readings': False, 'mandatory': None, 'missing': None}
    required = set(map(tuple, mission['candidate_cells'])) - set(map(tuple, mission['snapped_cells']))
    sampled = {tuple(math.floor((s['target_position_m'][i] - grid['origin_xy_m'][i]) /
                               grid['resolution_m']) for i in range(2)) for s in mission['samples']}
    missing = sorted(required - sampled)
    repeats = bool(mission['samples']) and all(
        len(s.get('readings_c', [])) == 3 and
        all(math.isfinite(v) for v in s['readings_c']) for s in mission['samples'])
    return {'mission_complete': mission['state'] == 'complete',
            'mandatory_samples_complete': bool(required) and not missing and mission['remaining'] == 0,
            'valid_three_readings': repeats, 'mandatory': len(required), 'missing': missing}


def unavailable(reason):
    return {'accepted':False,'gates':{'recordings_available':False},
            'failed_checks':[reason],'collision_events':None,'physical_return_error_m':None,
            'mandatory':None,'missing_mandatory':None,'last_simulation_time_s':None,
            'scope':'No complete usable recording; physical outcomes are unknown, not zero.'}


def audit(run, layout=None, marker_ids=None):
    if layout is None:
        saved_layout = run / 'evaluation/plant_layout.json'
        layout = read(saved_layout if saved_layout.exists() else ROOT / 'docs/factory_scene/plant_layout.json')
    if marker_ids is None:
        table=run/'perception/marker_ids.json'
        marker_ids=read(table if table.exists() else ROOT/'perception/marker_ids.json')
    required_rooms = set(marker_ids.values())
    robot_files=list((run/'logs').glob('robot_data_*.jsonl*'))
    truth_files=list((run/'logs').glob('ground_truth_*.jsonl*'))
    if len(robot_files)!=1:return unavailable('missing_or_ambiguous_controller_recording')
    if len(truth_files)!=1:return unavailable('missing_or_ambiguous_physical_recording')
    robot_path,truth_path=robot_files[0],truth_files[0]
    truth = [r for r in records(truth_path) if r['type'] == 'sample']
    if not truth:return unavailable('no_physical_samples')
    times = np.array([r['simulation_time_s'] for r in truth])
    assert np.all(np.diff(times) > 0), 'Truth timestamps are not increasing'
    positions = np.array([[r['true_pose']['x_m'], r['true_pose']['y_m']] for r in truth])
    visited = {room['code'] for room in layout['rooms']
               if any(interior(room, x, y) for x, y in positions[::4])}
    samples, seen, entered, handoffs = [], set(), set(), []
    for row in records(robot_path):
        if row['type'] == 'sample':
            samples.append({k: row.get(k) for k in ('simulation_time_s', 'room', 'pose_estimate')})
        elif row['type'] == 'perception':
            if row.get('door_room'): seen.add(row['door_room'])
            if row.get('entered'): entered.add(row['entered'])
        elif row['type'] == 'handoff':
            handoffs.append(row)
    if not samples:return unavailable('no_controller_samples')
    origin_time = samples[0]['simulation_time_s']
    origin = np.array([np.interp(origin_time, times, positions[:, i]) for i in range(2)])
    # A run started from a saved map begins where that map was handed over;
    # its home is where the map itself was started.
    from_map = read(run / 'from_map.json') if (run / 'from_map.json').exists() else None
    if from_map is not None:
        origin = np.array(from_map['home_world_m'], dtype=float)
    return_error = float(np.linalg.norm(positions[-1] - origin))
    contacts_known = all(isinstance(r.get('collision_events'), int) and
                         isinstance(r.get('body_contact'), bool) and
                         isinstance(r.get('contact_points_world_m'), list) for r in truth)
    zero_contacts = contacts_known and all(r['collision_events'] == 0 and not r['body_contact']
                                           and not r['contact_points_world_m'] for r in truth)
    truth_complete = bool(times[0] <= origin_time and
                      times[-1] >= samples[-1]['simulation_time_s'] and
                      float(np.diff(times).max(initial=0)) <= .5)
    if (run/'provenance.json').exists():
        truth_complete &= not read(run/'provenance.json').get('controller_recording_truncated_tail',False)
    exploration = [read(p) for p in sorted((run / 'logs').glob('exploration_*.json'))]
    missions = [read(p) for p in sorted((run / 'logs').glob('inspection_*.json'),key=mission_checkpoint_key)]
    maps = sorted((run / 'logs').glob('slam_*/map.json'))
    stopped_handoff = False
    for event in handoffs:
        t = event.get('simulation_time_s')
        if t is None: continue
        indices = np.flatnonzero((times >= t-.5) & (times <= t))
        if len(indices) < 2 or times[indices[-1]] - times[indices[0]] < .4: continue
        displacement = np.linalg.norm(positions[indices] - positions[indices[0]], axis=1)
        heading = np.unwrap([truth[i]['true_pose']['theta_rad'] for i in indices])
        if float(displacement.max()) < .01 and float(np.ptp(heading)) < .02:
            stopped_handoff = True
    checks = mission_checks(missions[-1] if missions else None, read(maps[-1]) if maps else None)
    source = read(run / 'source-manifest.json')
    source_unchanged = all(hashlib.sha256((run / name).read_bytes()).hexdigest() == value
                           for name, value in source.items())
    launch = read(run / 'launcher_outcome.json') if (run / 'launcher_outcome.json').exists() else {}
    correct, wrong, null_interior, late_null = Counter(), Counter(), Counter(), Counter()
    marked = [r for r in layout['rooms'] if r['code'] in required_rooms]
    previous_expected=object();transition_time=None
    for sample in samples:
        if (sample.get('pose_estimate') or {}).get('mode') != 'localising': continue
        t = sample['simulation_time_s']
        if not times[0] <= t <= times[-1]: continue
        x, y = [np.interp(t, times, positions[:, i]) for i in range(2)]
        expected,ambiguous=expected_room(marked,x,y)
        if ambiguous: continue
        if expected!=previous_expected:
            previous_expected=expected;transition_time=t
        settled=t-transition_time>=1.
        if expected is None:
            if settled and sample['room'] is not None:
                wrong['outside->' + str(sample['room'])] += 1
            continue
        if sample['room'] == expected: correct[expected] += 1
        elif sample['room'] is None:
            null_interior[expected] += 1
            if settled: late_null[expected] += 1
        elif settled: wrong[expected + '->' + str(sample['room'])] += 1
    gates = {k: checks[k] for k in ('mission_complete', 'mandatory_samples_complete', 'valid_three_readings')}
    gates.update(source_unchanged=source_unchanged, physical_trace_complete=truth_complete,
                 zero_physical_contacts=zero_contacts, physical_return_below_035m=return_error < .35,
                 exploration_complete=bool(exploration) and exploration[-1]['state'] == 'complete',
                 stopped_map_handoff=stopped_handoff and bool(maps),
                 all_marked_rooms_observed=required_rooms <= seen,
                 all_installed_signs_confirmed=bool(handoffs) and handoffs[-1].get('confirmed_markers',0)>=len(marker_ids),
                 all_marked_rooms_physically_entered=required_rooms <= visited,
                 all_marked_interiors_correctly_labelled=required_rooms <= set(correct) and not wrong and not late_null,
                 all_layout_room_interiors_visited={r['code'] for r in layout['rooms']} <= visited,
                 normal_observed_exit=launch.get('status') == 'exited' and launch.get('returncode') == 0 and
                                      launch.get('observer_result_exists') is True)
    scope = 'Single full-world operational attempt; room visits do not prove every square metre was mapped. No all-area coverage certification.'
    not_applicable = []
    if from_map is not None:
        # no mapping happened in this run, so these say nothing about it
        not_applicable = ['exploration_complete', 'stopped_map_handoff', 'all_installed_signs_confirmed']
        for name in not_applicable:
            gates.pop(name)
        scope = ('Inspection only, started from a saved map; mapping-phase gates are not applicable '
                 'and this is not a full acceptance run.')
    return {'accepted': all(gates.values()), 'gates': gates,
            'mode': 'inspection_from_map' if from_map is not None else 'full_run',
            'not_applicable_gates': not_applicable,
            'failed_checks': [name for name, good in gates.items() if not good],
            'last_simulation_time_s': float(times[-1]), 'physical_return_error_m': return_error,
            'collision_events': max(r.get('collision_events', -1) for r in truth) if contacts_known else None,
            'mandatory': checks['mandatory'], 'missing_mandatory': checks['missing'],
            'required_marked_rooms': sorted(required_rooms), 'observed_doors': sorted(seen),
            'reported_entries': sorted(entered), 'physical_room_visits': sorted(visited),
            'unvisited_layout_rooms': sorted({r['code'] for r in layout['rooms']} - visited),
            'correct_interior_labels': dict(correct), 'wrong_interior_labels': dict(wrong),
            'missing_interior_labels': dict(null_interior),
            'missing_labels_after_transition_grace': dict(late_null),
            'room_transition_grace_s':1.,
            'exploration': exploration, 'mission_states': [{'state':m['state'], 'reason':m['reason']} for m in missions],
            'scope': scope}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--require-pass', action='store_true')
    args = parser.parse_args()
    result = audit(args.run)
    args.output.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))
    if args.require_pass and not result['accepted']: sys.exit(1)
