"""Replay the retained primary-scan raster failure without Webots or ground truth."""
import argparse
import copy
import gzip
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.inspection import InspectionMission
from localisation import GridMap
from slam import LidarModel, Slam
from slam.mapping import build_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, default=ROOT / 'docs/validation/2026-11-23-navigation-regressions')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    trial = args.evidence / 'trials/nov23_original_l2s4'
    pair = trial / 'layout_2_seed_4'
    with gzip.open(pair / 'mapping/robot-recording.jsonl.gz', 'rt') as stream:
        rows = [json.loads(line) for line in stream]
    metadata = next(r for r in rows if r.get('type') == 'metadata')
    samples = [r for r in rows if r.get('type') == 'sample']
    terminal = next((r for r in samples if r.get('exploration_state') == 'incomplete'), samples[-1])
    failure = json.loads(next(pair.glob('exploration_*.json')).read_text())
    target = failure['disconnected_goals'][0]
    p = terminal['pose_estimate']['pose']
    start = [p['x_m'], p['y_m'], p['theta_rad']]
    view = GridMap.load(next(pair.glob('mapping_view_*.json')))
    config = json.loads((trial / 'inspection-config.json').read_text())
    slam = Slam(LidarModel.from_metadata(metadata), max_keyframes=config['max_keyframes'], **config['slam'])
    matched, matched_time = None, None
    for row in samples:
        time = row['simulation_time_s']
        if time > terminal['simulation_time_s']:
            break
        pose = row['odometry']
        slam.update(row['lidar_ranges_m'], (pose['x_m'], pose['y_m'], pose['theta_rad']), time)
        # The controller's mapping view can precede the terminal sample by a refresh interval.
        if time >= terminal['simulation_time_s'] - 6.0:
            grid = build_map(slam, view.resolution)
            if np.array_equal(view.data, grid['data']) and np.array_equal(view.origin, grid['origin_xy_m']):
                matched, matched_time = copy.deepcopy(slam), time
    if matched is None:
        raise RuntimeError('The recorded mapping view was not reproduced exactly; no resolution claim is certified.')
    args.output.mkdir(parents=True, exist_ok=True)
    result = {'recorded_map_exact_replay': True, 'matching_timestamp_s': matched_time,
              'start_m_rad': start, 'target_m': target, 'resolutions': {}}
    for resolution in [0.2, 0.1]:
        data = build_map(matched, resolution)
        grid = GridMap(data['data'], resolution, data['origin_xy_m'])
        mission = InspectionMission(grid, start, allow_start_margin=True)
        result['resolutions'][str(resolution)] = mission.navigation_diagnostics(mission.cell(target))
        (args.output / f'map-{resolution}.json').write_text(json.dumps(data))
    assert result['resolutions']['0.2']['raw_known_free_connection']
    assert not result['resolutions']['0.2']['static_inflated_connection']
    assert result['resolutions']['0.1']['static_inflated_connection']
    (args.output / 'replay.json').write_text(json.dumps(result, indent=2))
    print('Exact recorded 0.2 m map reproduced. Same scans and poses: 0.2 m blocked; 0.1 m route available.')


if __name__ == '__main__':
    main()
