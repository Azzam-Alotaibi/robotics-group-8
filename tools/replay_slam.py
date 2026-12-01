"""Replay a recorded run through SLAM offline and score it against ground truth.

Feeds the logged lidar scans and wheel odometry through slam.Slam with the
settings and scan period from a config file, takes the pose SLAM held at each
keyframe (what the robot believed at that moment) and compares it with the
simulator's true pose. Use it to check a SLAM change on old runs without
starting Webots. Reads the logs only. Run from the repository root:

    python tools/replay_slam.py LOGS_DIR [--config config/inspection_factory.json]
        [--until SECONDS] [--set manhattan_heading=false] [--align first|fit] [--out keyframes.csv]

The SLAM map frame is the robot pose at the first keyframe, so it is placed on
the true first pose before errors are measured. --align fit instead fits a
rigid transform over the first 60 s; that is unreliable when the robot mostly
turns on the spot at the start, as it does in the small layouts.
"""
import argparse
import bisect
import collections
import csv
import glob
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.getcwd())
from slam import LidarModel, Slam  # noqa: E402


def read_truth(path):
    times, poses = [], []
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if record.get('type') == 'sample' and 'true_pose' in record:
                pose = record['true_pose']
                times.append(record['simulation_time_s'])
                poses.append((pose['x_m'], pose['y_m'], pose['theta_rad']))
    return times, np.array(poses)


def replay(robot_path, config, truth_times, truth_poses, until=None):
    period = config.get('scan_period_s', 0.128)
    slam, frames, last_scan, start = None, [], -math.inf, None
    started = time.time()
    with open(robot_path, encoding='utf-8', errors='replace') as f:
        for line in f:
            if not line.startswith('{'):
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if record.get('type') == 'metadata' and slam is None:
                safety = record.get('safety_lidar')
                slam = Slam(LidarModel.from_metadata(record), max_keyframes=config.get('max_keyframes', 600),
                            safety_lidar=LidarModel.from_metadata({**record, 'lidar': safety}) if safety else None,
                            **config.get('slam', {}))
                continue
            if record.get('type') != 'sample' or slam is None:
                continue
            # Only the mapping phase runs SLAM; localisation starts afterwards.
            if (record.get('pose_estimate') or {}).get('mode') not in (None, 'mapping'):
                break
            t = record['simulation_time_s']
            start = t if start is None else start
            if until is not None and t - start > until:
                break
            if t - last_scan < period - 1e-9 or len(slam.keyframes) >= slam.max_keyframes:
                continue
            odometry = record['odometry']
            before = len(slam.keyframes)
            slam.update(record['lidar_ranges_m'], [odometry['x_m'], odometry['y_m'], odometry['theta_rad']], t,
                        safety_ranges=record.get('safety_lidar_ranges_m'))
            last_scan = t
            if len(slam.keyframes) > before:
                i = min(bisect.bisect_left(truth_times, t), len(truth_times) - 1)
                frames.append((t - start, slam.graph.poses[-1].copy(), truth_poses[i],
                               slam.keyframes[-1].status))
                if len(frames) % 500 == 0:
                    print(f'  {len(frames)} keyframes, t={t - start:.0f} s, '
                          f'{time.time() - started:.0f} s elapsed', flush=True)
    if slam is None or not frames:
        raise SystemExit('No mapping-phase scans found in ' + robot_path)
    slam.finish()
    return slam, frames, time.time() - started


def first_pose_frame(first_truth):
    # The SLAM frame is the robot pose at the first keyframe.
    c, s = math.cos(first_truth[2]), math.sin(first_truth[2])
    return np.array([[c, -s], [s, c]]), np.asarray(first_truth[:2])


def fit_frame(estimate, truth, mask):
    # Rigid 2D fit (Kabsch) from the SLAM frame to the ground-truth frame.
    e, g = estimate[mask] - estimate[mask].mean(0), truth[mask] - truth[mask].mean(0)
    u, _, vt = np.linalg.svd(e.T @ g)
    if np.linalg.det(u @ vt) < 0:
        vt[-1] *= -1
    rotation = (u @ vt).T
    return rotation, truth[mask].mean(0) - estimate[mask].mean(0) @ rotation.T


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('logs', help='folder with robot_data_*.jsonl and ground_truth_*.jsonl')
    parser.add_argument('--config', default='config/inspection_factory.json')
    parser.add_argument('--until', type=float, default=None, help='stop after this many simulated seconds')
    parser.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                        help='override a SLAM setting, value as JSON, e.g. manhattan_heading=false')
    parser.add_argument('--align', choices=('first', 'fit'), default='first',
                        help='place the SLAM frame on the true first pose, or fit it over the first 60 s')
    parser.add_argument('--out', default=None, help='keyframe CSV, default replay_slam.csv in the logs folder')
    args = parser.parse_args()

    with open(args.config, encoding='utf-8') as f:
        config = json.load(f)
    for item in args.set:
        key, value = item.split('=', 1)
        config.setdefault('slam', {})[key] = json.loads(value)
    robot_path = sorted(glob.glob(os.path.join(args.logs, 'robot_data_*.jsonl')))[-1]
    truth_path = sorted(glob.glob(os.path.join(args.logs, 'ground_truth_*.jsonl')))[-1]
    truth_times, truth_poses = read_truth(truth_path)
    slam, frames, elapsed = replay(robot_path, config, truth_times, truth_poses, args.until)

    times = np.array([frame[0] for frame in frames])
    online = np.array([frame[1][:2] for frame in frames])
    truth = np.array([frame[2][:2] for frame in frames])
    final = np.array([pose[:2] for pose in slam.graph.poses[:len(frames)]])
    if args.align == 'first':
        rotation, shift = first_pose_frame(frames[0][2])
    else:
        rotation, shift = fit_frame(online, truth, times <= 60)
    online_error = np.hypot(*(online @ rotation.T + shift - truth).T)
    turn = math.atan2(rotation[1, 0], rotation[0, 0])
    heading_error = np.degrees(np.abs((np.array([f[1][2] for f in frames]) + turn
                                       - np.array([f[2][2] for f in frames]) + np.pi) % (2 * np.pi) - np.pi))
    final_error = np.hypot(*(final @ rotation.T + shift - truth).T)
    kinds = collections.Counter(edge.kind for edge in slam.graph.edges)

    print(f'replayed {times[-1]:.0f} s, {len(frames)} keyframes in {elapsed:.0f} s; '
          f'{kinds["loop"]} loop closures, {kinds["heading"]} heading edges, {slam.reanchors} reanchors')
    print(f'slam settings: {config.get("slam")}; frame aligned by {args.align}')
    if slam.heading_prior is not None:
        prior = slam.heading_prior
        print(f'heading prior: axis {math.degrees(prior.axis or 0):.2f} deg, '
              f"{prior.applied} corrections ({prior.recovered} after a steady offset), {prior.rejected} rejected")
    print(f'\nonline error: median {np.median(online_error):.2f} m, '
          f'p95 {np.percentile(online_error, 95):.2f} m, max {online_error.max():.2f} m')
    print(f'online heading error: median {np.median(heading_error):.2f} deg, '
          f'p95 {np.percentile(heading_error, 95):.2f} deg, max {heading_error.max():.2f} deg')
    print(f'after final optimisation: median {np.median(final_error):.2f} m, '
          f'p95 {np.percentile(final_error, 95):.2f} m, max {final_error.max():.2f} m')
    print(f'\n{"from s":>7}{"to s":>7}{"median":>8}{"max":>7}  keyframe status')
    for start in np.arange(0, times[-1] + 1, 300):
        window = (times >= start) & (times < start + 300)
        if window.any():
            status = collections.Counter(frames[k][3] for k in np.flatnonzero(window))
            print(f'{start:7.0f}{start + 300:7.0f}{np.median(online_error[window]):8.2f}'
                  f'{online_error[window].max():7.2f}  '
                  + ', '.join(f'{name} {count}' for name, count in status.most_common(4)))

    out = args.out or os.path.join(args.logs, 'replay_slam.csv')
    with open(out, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['t_s', 'est_x', 'est_y', 'true_x', 'true_y', 'online_err_m', 'final_err_m', 'status'])
        for k, (t, estimate, true, status) in enumerate(frames):
            writer.writerow([f'{t:.2f}', f'{estimate[0]:.3f}', f'{estimate[1]:.3f}', f'{true[0]:.3f}',
                             f'{true[1]:.3f}', f'{online_error[k]:.3f}', f'{final_error[k]:.3f}', status])
    print(f'\nkeyframes written to {out}')


if __name__ == '__main__':
    main()
