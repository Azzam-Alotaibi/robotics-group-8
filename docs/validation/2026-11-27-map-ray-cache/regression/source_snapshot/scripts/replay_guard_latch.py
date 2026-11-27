"""Replay an inspection run offline to check the guard_blocked latch.

Adapted from the teammate-supplied replay_guard_latch.py. The additional
report and assertion measure stale feedback, not physical mission success.

Feeds the logged pose estimates, drive scans (lidar + sonar + low scan) and
odometry of one run into InspectionMission, with guard_motion in the loop the
way the robot controller uses it, and prints every change of mission state.

    python replay_guard_latch.py <run>/layout_1_seed_4 uniform
    python replay_guard_latch.py <run>/layout_1_seed_4 uniform --code ~/rg8   # test a fix

<pair dir> is one layout_X_seed_Y folder from run_inspection_experiments.py.
By default the code saved with that run is used; --code points at another
checkout instead. The poses are the logged ones, so once the replay asks for a
different motion than the robot did, it only shows what the mission would
command next, not where the robot would go.

The controller logic for the flag is copied in set_guard_flag() below; if you
change it in the controller, change it here too.
"""
import argparse
import glob
import gzip
import json
import math
import os
import sys
from pathlib import Path


def set_guard_flag(mission, guard_state):
    # same as the inspection branch of the robot controller
    if guard_state == 'path_blocked':
        mission.guard_blocked = True
    elif guard_state in ('ready', 'reverse_slow', 'turn_only'):
        mission.guard_blocked = False


def scan_angles(spec):
    fov, n = spec['field_of_view_rad'], spec['horizontal_resolution']
    return [fov / 2 - (i + .5) * fov / n for i in range(n)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pair')
    ap.add_argument('strategy', choices=('uniform', 'adaptive'))
    ap.add_argument('--code', help='repo to import the code from (default: the run snapshot)')
    ap.add_argument('--no-guard', action='store_true', help='leave the guard out of the loop')
    ap.add_argument('--json', type=Path, help='write a compact replay report')
    ap.add_argument('--assert-no-idle-latch', action='store_true',
                    help='fail if a previous veto persists through idle commands for over one second')
    args = ap.parse_args()

    run = os.path.join(args.pair, args.strategy)
    sys.path.insert(0, os.path.expanduser(args.code) if args.code else run)
    from localisation.grid_markov import GridMap
    from integration.inspection import InspectionMission
    from integration.motion_guard import guard_motion
    from integration.proximity import sonar_observations
    from integration.robot_geometry import pioneer_clearance
    from integration.safety_scan import body_observations

    grid = GridMap.load(glob.glob(os.path.join(args.pair, 'mapping/logs/slam_*/map.json'))[0])
    settings = json.load(open(os.path.join(run, 'config/inspection.json')))['inspection']
    log = sorted(glob.glob(os.path.join(run, 'logs/robot_data_*.jsonl*')))[0]
    reader = gzip.open if log.endswith('.gz') else open
    with reader(log, 'rt', encoding='utf-8') as handle:
        records = [json.loads(line) for line in handle]
    meta = next(r for r in records if r['type'] == 'metadata')
    rows = [r for r in records if r['type'] == 'sample']
    lidar, low = meta['lidar'], meta['safety_lidar']
    lidar_angles, low_angles = scan_angles(lidar), scan_angles(low)

    def pose_of(row):
        p = row['pose_estimate']['pose']
        return p['x_m'], p['y_m'], p['theta_rad']

    mission = InspectionMission(grid, pose_of(rows[0]), args.strategy, **settings)
    # the controller sends the robot back to the map origin, not the start pose
    mission.home = mission.cell((0., 0.))
    mission.home_position = (0., 0.)
    measured = (0., 0.)
    last = None
    latch_since = None
    longest_latch = 0.
    first_divergence = None
    accepted_after_veto = None
    last_veto = None
    for row in rows:
        # the drive scans the controller passes to the mission and the guard
        sonar_r, sonar_a = sonar_observations(row['sonar_values'])
        low_r, low_a = body_observations(row['safety_lidar_ranges_m'], low_angles,
                                         low['min_range_m'], low['max_range_m'])
        ranges = list(row['lidar_ranges_m']) + list(sonar_r) + list(low_r)
        angles = lidar_angles + list(sonar_a) + list(low_a)
        odo = row['odometry']
        v, w = mission.update(pose_of(row), ranges, angles, row.get('temperature_c'),
                              row['simulation_time_s'],
                              odometry=(odo['x_m'], odo['y_m'], odo['theta_rad']),
                              allow_reverse=row.get('rear_observed_clear', False))
        guard = '-'
        if not args.no_guard:
            gv, gw, guard = guard_motion(ranges, angles, v, w, True, *measured,
                                         clearance_fn=pioneer_clearance)
            set_guard_flag(mission, guard)
            if guard in ('path_blocked', 'scan_not_ready'):
                mission.reset_passage(retry=False)
            measured = (gv, gw)
            if guard == 'path_blocked':
                last_veto = row['simulation_time_s']
            if guard in ('ready', 'reverse_slow', 'turn_only') and last_veto is not None:
                if accepted_after_veto is None:
                    accepted_after_veto = row['simulation_time_s']
            if guard == 'idle' and mission.guard_blocked:
                if latch_since is None:
                    latch_since = row['simulation_time_s']
                longest_latch = max(longest_latch, row['simulation_time_s'] - latch_since)
            else:
                latch_since = None
        recorded = row.get('requested_motion')
        if (recorded is not None and first_divergence is None and
                (abs(v-recorded['linear_m_s']) > .01 or abs(w-recorded['angular_rad_s']) > .01)):
            first_divergence = row['simulation_time_s']
        state = (mission.state, mission.reason, mission.target,
                 mission.blocked_since is not None, mission.guard_blocked, guard,
                 round(v, 2), round(w, 2))
        if state != last:
            print(f"{row['simulation_time_s']:7.2f}  state={state[0]} reason={state[1]} target={state[2]} "
                  f"blocked={state[3]} guard_blocked={state[4]} guard={state[5]} cmd=({state[6]}, {state[7]})")
            last = state
        if mission.state != 'inspecting':
            break
    print(f"end of log at {rows[-1]['simulation_time_s']:.2f} s, mission {mission.state} ({mission.reason})")
    report = {'state': mission.state, 'reason': mission.reason,
              'processed_until_s': row['simulation_time_s'],
              'longest_idle_veto_latch_s': longest_latch,
              'first_requested_motion_divergence_s': first_divergence,
              'first_guard_accepted_after_veto_s': accepted_after_veto,
              'scope': 'Recorded observations only. After command divergence, this is not a physical trajectory or completion test.',
              'braking_model': 'Previous guarded command approximates measured braking velocity, as in the supplied replay; physical runs use encoder velocity.'}
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report))
    if args.assert_no_idle_latch and longest_latch > 1.:
        raise SystemExit('Previous veto latched across idle replans')


if __name__ == '__main__':
    main()
