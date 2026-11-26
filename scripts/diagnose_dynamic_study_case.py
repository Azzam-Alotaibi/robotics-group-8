"""Inspect a failed recorded planner state; this is not a physical replay.

Requires the project's numerical dependencies. Full sensor recordings are
retained for unsuccessful phases by archive_dynamic_study.py.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def diagnose(evidence, case, strategy, code):
    for name, expected in read(evidence / 'runtime-source.json').items():
        content = (code / name).read_text(encoding='utf-8-sig').replace('\r\n', '\n').encode()
        assert hashlib.sha256(content).hexdigest() == expected, f'Use the recorded runtime: {name}'
    sys.path.insert(0, str(code))
    from integration.inspection import InspectionMission
    from integration.footprint_search import known_footprint, map_escape_limits, blocked_clearances
    from integration.proximity import sonar_observations
    from integration.safety_scan import body_observations
    from localisation import GridMap

    pair = evidence / case
    phase = pair / strategy
    recording = phase / 'robot-recording.jsonl.gz'
    with gzip.open(recording, 'rt', encoding='utf-8') as handle:
        records = [json.loads(line) for line in handle]
    meta = next(r for r in records if r['type'] == 'metadata')
    rows = [r for r in records if r.get('type') == 'sample' and r.get('pose_estimate')]
    assert rows, 'No estimated poses were recorded'
    def angles(spec):
        fov, n = spec['field_of_view_rad'], spec['horizontal_resolution']
        return [fov / 2 - (i + .5) * fov / n for i in range(n)]
    def pose(row):
        return tuple(row['pose_estimate']['pose'][key] for key in ('x_m', 'y_m', 'theta_rad'))
    grid = GridMap.load(pair / 'mapping/map.json')
    settings = read(phase / 'config-inspection.json')['inspection']
    saved = read(phase / 'mission.json')
    # Use the mission's saved entrance, which can differ from the first logged pose.
    start_pose = (*saved['home_position_m'], pose(rows[0])[2])
    mission = InspectionMission(grid, start_pose, strategy, **settings)
    diagnostic = saved['navigation_diagnostics']
    mission.target = tuple(diagnostic['target_cell']) if diagnostic['target_cell'] is not None else None
    primary_angles, low_angles = angles(meta['lidar']), angles(meta['safety_lidar'])
    for row in rows:
        if row['simulation_time_s'] < rows[-1]['simulation_time_s'] - 2.:
            continue
        sonar_r, sonar_a = sonar_observations(row['sonar_values'])
        low_r, low_a = body_observations(row['safety_lidar_ranges_m'], low_angles,
            meta['safety_lidar']['min_range_m'], meta['safety_lidar']['max_range_m'])
        ranges = row['lidar_ranges_m'] + list(sonar_r) + list(low_r)
        ray_angles = primary_angles + list(sonar_a) + list(low_a)
        mission.observe_obstacles(pose(row), ranges, ray_angles, row['simulation_time_s'])
    current_pose = pose(rows[-1])
    cell = mission.cell(current_pose[:2])
    blocked = blocked_clearances(grid, current_pose[:2], current_pose[2])
    cells = None if blocked is None else [
        {'cell': list(c), 'overlap_m': -depth, 'occupancy_probability': float(grid.data[c[1], c[0]]),
         'classification': 'occupied' if grid.occupied[c[1], c[0]] else 'unknown'}
        for c, depth in blocked.items()]
    return {'case': case, 'strategy': strategy, 'recorded_state': saved['state'],
            'recorded_reason': saved['reason'], 'visited': saved['visited'], 'remaining': saved['remaining'],
            'pose_m_rad': current_pose, 'cell': cell, 'footprint_blocked_cells': cells,
            'strict_known_body_footprint': known_footprint(grid, current_pose[:2], current_pose[2]),
            'existing_occupied_escape_limits': [list(c) for c in map_escape_limits(grid, current_pose[:2], current_pose[2])],
            'observed_dynamic_hits': len(mission.dynamic_hits),
            'current_cell_in_live_inflation': cell in mission.dynamic,
            'static_circle_path_cells': len(mission.plan(cell, mission.target, set())) if mission.target is not None else None,
            'live_circle_escape_cells': len(mission.escape_path(cell, set(mission.dynamic))),
            'live_holding_route_cells': len(mission.holding_path(cell, set(mission.dynamic))),
            'rear_observed_clear': rows[-1].get('rear_observed_clear'),
            'reverse_trail_known': rows[-1].get('reverse_trail_known'),
            'note': 'Recorded-state feasibility only. No altered command trajectory or physical recovery is demonstrated.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('case', help='For example layout_0_seed_1')
    parser.add_argument('strategy', choices=('uniform', 'adaptive'))
    parser.add_argument('--code', type=Path, default=ROOT)
    args = parser.parse_args()
    print(json.dumps(diagnose(args.evidence, args.case, args.strategy, args.code), indent=2))
