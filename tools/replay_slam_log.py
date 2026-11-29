# Offline SLAM replay: feed a recorded log back into slam.Slam and compare with ground truth.
# Usage: python3 tools/replay_slam_log.py ROBOT_LOG GROUND_TRUTH_LOG --out OUT_DIR [--until SECONDS]

import argparse
import csv
import json
import math
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from slam import LidarModel, Slam
from slam.geometry import between, compose, wrap_angle

CHECKPOINTS = [500, 1000, 1400, 2000]

def load_ground_truth(path):
    times, poses = [], []
    with open(path, encoding='utf-8') as f:
        for line in f:
            record = json.loads(line)
            if record.get('type') != 'sample':
                continue
            p = record['true_pose']
            times.append(record['simulation_time_s'])
            poses.append([p['x_m'], p['y_m'], p['theta_rad']])
    return np.array(times), np.array(poses)

def nearest(times, values, t):
    i = int(np.searchsorted(times, t))
    if i == len(times) or (i > 0 and t - times[i - 1] < times[i] - t):
        i -= 1
    return values[i].copy()

def pose_error(estimate, truth):
    # position error (m), heading error (deg)
    d = between(truth, estimate)
    return math.hypot(d[0], d[1]), abs(math.degrees(d[2]))

def rnd(value, digits=3):
    return None if value is None else round(float(value), digits)

def replay(args, config, gt_times, gt_poses):
    log = open(args.robot_log, encoding='utf-8')
    metadata = json.loads(log.readline())
    # same set-up as pose_pipeline.py
    lidar = LidarModel.from_metadata(metadata)
    safety = metadata.get('safety_lidar')
    safety_model = LidarModel.from_metadata({**metadata, 'lidar': safety}) if safety else None
    slam = Slam(lidar, max_keyframes=config.get('max_keyframes', 600),
                safety_lidar=safety_model, **config.get('slam', {}))
    scan_period = config.get('scan_period_s', 0.128)

    rows, loops, online = [], [], []
    last_scan_time = -math.inf
    gt0 = odom0 = None
    started = time.time()
    next_report = 200.0
    now = 0.0

    for line in log:
        sample = json.loads(line)
        if sample.get('type') != 'sample':
            continue
        now = sample['simulation_time_s']
        if args.until is not None and now > args.until:
            break
        estimate = sample.get('pose_estimate') or {}
        if estimate.get('mode', 'mapping') != 'mapping':
            print(f'Mapping stopped in the log at {now:.1f} s')
            break
        o = sample['odometry']
        odometry = np.array([o['x_m'], o['y_m'], o['theta_rad']])

        if now > last_scan_time and now - last_scan_time >= scan_period - 1e-9:
            if len(slam.keyframes) >= slam.max_keyframes:
                print(f'Keyframe limit reached at {now:.1f} s')
                break
            count_before = len(slam.keyframes)
            loop_before = slam.last_loop
            slam.update(sample['lidar_ranges_m'], odometry, now,
                        safety_ranges=sample.get('safety_lidar_ranges_m'))
            last_scan_time = now
            closed_loop = slam.last_loop != loop_before

            if len(slam.keyframes) > count_before:
                k = len(slam.keyframes) - 1
                frame = slam.keyframes[k]
                world = nearest(gt_times, gt_poses, now)
                if gt0 is None:
                    # map frame starts at the first keyframe
                    gt0, odom0 = world.copy(), frame.odometry.copy()
                truth = between(gt0, world)
                odom = between(odom0, frame.odometry)
                pose = slam.graph.poses[k].copy()
                err, yaw_err = pose_error(pose, truth)
                odom_err, odom_yaw_err = pose_error(odom, truth)
                rows.append({'index': k, 'time_s': now, 'status': frame.status,
                             'mapped': frame.mapped, 'rmse_m': frame.rmse, 'overlap': frame.overlap,
                             'world_x': world[0], 'world_y': world[1],
                             'truth': truth, 'slam': pose, 'odom': odom,
                             'error_m': err, 'yaw_error_deg': yaw_err,
                             'odom_error_m': odom_err, 'odom_yaw_error_deg': odom_yaw_err,
                             'loop': closed_loop})

            if closed_loop:
                edge = slam.graph.edges[-1]
                old_world = nearest(gt_times, gt_poses, slam.keyframes[edge.first].timestamp)
                new = rows[-1]
                loops.append({'time_s': now, 'new_index': edge.second, 'old_index': edge.first,
                              'old_time_s': slam.keyframes[edge.first].timestamp,
                              'world_x': new['world_x'], 'world_y': new['world_y'],
                              'old_world_x': old_world[0], 'old_world_y': old_world[1],
                              'true_gap_m': math.hypot(new['world_x'] - old_world[0],
                                                       new['world_y'] - old_world[1]),
                              'error_before_m': rows[-2]['error_m'] if len(rows) > 1 else None,
                              'error_after_m': new['error_m']})

        # compare with the pose logged online
        logged = estimate.get('pose')
        if logged and slam.keyframes:
            mine = compose(slam.graph.poses[-1], between(slam.keyframes[-1].odometry, odometry))
            online.append((now, math.hypot(mine[0] - logged['x_m'], mine[1] - logged['y_m']),
                           abs(math.degrees(wrap_angle(mine[2] - logged['theta_rad'])))))

        if now >= next_report:
            print(f'  {now:.0f} s simulated, {len(slam.keyframes)} keyframes, '
                  f'{len(loops)} loops, {time.time() - started:.0f} s elapsed')
            next_report += 200.0

    log.close()
    return slam, rows, loops, online, now

def summarise(slam, rows, loops, online, end_time):
    # error added at each keyframe step: SLAM vs odometry
    steps, by_status = [], {}
    for a, b in zip(rows, rows[1:]):
        if b['loop']:
            continue
        true_step = between(a['truth'], b['truth'])
        slam_step = between(a['slam'], b['slam'])
        odom_step = between(a['odom'], b['odom'])
        b['step_yaw_error_deg'] = math.degrees(wrap_angle(slam_step[2] - true_step[2]))
        b['odom_step_yaw_error_deg'] = math.degrees(wrap_angle(odom_step[2] - true_step[2]))
        slam_xy = float(np.linalg.norm(slam_step[:2] - true_step[:2]))
        odom_xy = float(np.linalg.norm(odom_step[:2] - true_step[:2]))
        steps.append(b)
        by_status.setdefault(b['status'], []).append(
            (abs(b['step_yaw_error_deg']), abs(b['odom_step_yaw_error_deg']), slam_xy, odom_xy))

    status_table = {}
    for status, values in by_status.items():
        values = np.array(values)
        status_table[status] = {'steps': len(values),
                                'mean_abs_yaw_slam_deg': rnd(values[:, 0].mean()),
                                'mean_abs_yaw_odom_deg': rnd(values[:, 1].mean()),
                                'total_abs_yaw_slam_deg': rnd(values[:, 0].sum(), 1),
                                'total_abs_yaw_odom_deg': rnd(values[:, 1].sum(), 1),
                                'mean_xy_slam_m': rnd(values[:, 2].mean(), 4),
                                'mean_xy_odom_m': rnd(values[:, 3].mean(), 4)}

    worst = sorted(steps, key=lambda r: abs(r['step_yaw_error_deg']), reverse=True)[:10]
    worst_steps = [{'time_s': rnd(r['time_s'], 1), 'status': r['status'],
                    'world_xy': [rnd(r['world_x'], 2), rnd(r['world_y'], 2)],
                    'slam_step_yaw_error_deg': rnd(r['step_yaw_error_deg']),
                    'odom_step_yaw_error_deg': rnd(r['odom_step_yaw_error_deg'])} for r in worst]

    times = np.array([r['time_s'] for r in rows])
    checkpoints = {}
    for t in CHECKPOINTS + [end_time]:
        if t > times[-1] + 1:
            continue
        r = rows[int(np.argmin(np.abs(times - t)))]
        checkpoints[f'{t:.0f}s'] = {'slam_m': rnd(r['error_m']), 'slam_yaw_deg': rnd(r['yaw_error_deg'], 1),
                                    'odom_m': rnd(r['odom_error_m']), 'odom_yaw_deg': rnd(r['odom_yaw_error_deg'], 1)}

    errors = np.array([r['error_m'] for r in rows])
    odom_errors = np.array([r['odom_error_m'] for r in rows])
    online = np.array(online) if online else np.zeros((0, 3))
    big = online[online[:, 1] > 0.05] if len(online) else online
    return {
        'replayed_until_s': rnd(end_time, 1),
        'keyframes': len(slam.keyframes),
        'mapped_keyframes': sum(f.mapped for f in slam.keyframes),
        'reanchors': slam.reanchors,
        'loop_candidates_checked': slam.loop_candidates,
        'loop_closures_accepted': len(loops),
        'icp_status_counts': dict(Counter(r['status'] for r in rows)),
        'online_match': {'samples': len(online),
                         'mean_diff_m': rnd(online[:, 1].mean()) if len(online) else None,
                         'max_diff_m': rnd(online[:, 1].max()) if len(online) else None,
                         'max_yaw_diff_deg': rnd(online[:, 2].max()) if len(online) else None,
                         'first_time_over_5cm_s': rnd(big[0, 0], 2) if len(big) else None},
        'slam_error_m': {'mean': rnd(errors.mean()), 'max': rnd(errors.max()), 'final': rnd(errors[-1])},
        'odometry_error_m': {'mean': rnd(odom_errors.mean()), 'max': rnd(odom_errors.max()),
                             'final': rnd(odom_errors[-1])},
        'checkpoints': checkpoints,
        'step_error_by_status': status_table,
        'worst_heading_steps': worst_steps,
    }

def write_csv(path, rows, fields):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k) for k in fields})

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('robot_log', type=Path)
    parser.add_argument('ground_truth', type=Path)
    parser.add_argument('--config', type=Path, default=ROOT / 'config' / 'inspection_factory.json')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--until', type=float, default=None)
    args = parser.parse_args()

    config = json.loads(args.config.read_text())
    print('Loading ground truth ...')
    gt_times, gt_poses = load_ground_truth(args.ground_truth)
    print(f'  {len(gt_times)} records')
    print('Replaying SLAM ...')
    slam, rows, loops, online, end_time = replay(args, config, gt_times, gt_poses)
    if not rows:
        print('No keyframes were created')
        return
    summary = summarise(slam, rows, loops, online, end_time)

    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    for r in rows:
        for name in ('truth', 'slam', 'odom'):
            r[name + '_x'], r[name + '_y'], r[name + '_theta'] = (float(v) for v in r[name])
    write_csv(args.out / 'keyframes.csv', rows,
              ['index', 'time_s', 'status', 'mapped', 'rmse_m', 'overlap', 'world_x', 'world_y',
               'truth_x', 'truth_y', 'truth_theta', 'slam_x', 'slam_y', 'slam_theta',
               'odom_x', 'odom_y', 'odom_theta', 'error_m', 'yaw_error_deg',
               'odom_error_m', 'odom_yaw_error_deg', 'step_yaw_error_deg',
               'odom_step_yaw_error_deg', 'loop'])
    write_csv(args.out / 'loops.csv', loops,
              ['time_s', 'new_index', 'old_index', 'old_time_s', 'world_x', 'world_y',
               'old_world_x', 'old_world_y', 'true_gap_m', 'error_before_m', 'error_after_m'])
    print(json.dumps(summary, indent=2))
    print(f'Saved results to {args.out}')

if __name__ == '__main__':
    main()