import json
from pathlib import Path

import numpy as np

from .geometry import between, rotation
from .mapping import build_map
from .pipeline import LidarModel, Slam, odometry_sigmas


def replay(path, angle_convention='webots', loop_closure=True):
    with Path(path).open(encoding='utf-8') as source:
        first = source.readline()
        if not first:
            raise ValueError('The sensor log is empty')
        metadata = json.loads(first)
        safety=metadata.get('safety_lidar')
        safety_model=LidarModel.from_metadata({**metadata,'lidar':safety},angle_convention) if safety else None
        slam = Slam(LidarModel.from_metadata(metadata, angle_convention), loop_closure=loop_closure,
                    safety_lidar=safety_model)
        for line_number, line in enumerate(source, 2):
            if not line.strip():
                continue
            try:
                sample = json.loads(line)
                if sample.get('type') != 'sample':
                    continue
                odom = sample['odometry']
                slam.update(sample['lidar_ranges_m'],
                            [odom['x_m'], odom['y_m'], odom['theta_rad']],
                            sample['simulation_time_s'],safety_ranges=sample.get('safety_lidar_ranges_m'))
            except (ValueError, KeyError, TypeError) as error:
                raise ValueError(f'{path}:{line_number}: {error}') from error
    slam.finish()
    return slam


def save_run(slam, directory, resolution=0.1, source=None):
    slam.finish()
    grid = build_map(slam, resolution)
    initial = slam.keyframes[0].odometry
    records = []
    for frame, pose in zip(slam.keyframes, slam.graph.poses):
        records.append({'simulation_time_s': frame.timestamp, 'pose': pose.tolist(),
                        'odometry': between(initial, frame.odometry).tolist(),
                        'mapped': frame.mapped, 'status': frame.status,
                        'rmse_m': frame.rmse, 'overlap': frame.overlap})
    motion = between(slam.keyframes[-1].odometry, slam.last_odometry)
    jacobian = np.eye(3)
    rotated = rotation(slam.graph.poses[-1][2]) @ motion[:2]
    jacobian[:2, 2] = [-rotated[1], rotated[0]]
    covariance = jacobian @ slam.graph.last_covariance() @ jacobian.T
    if np.linalg.norm(motion) > 1e-10:
        covariance += np.diag(odometry_sigmas(motion) ** 2)
    position_sigma = max(resolution, float(np.sqrt(np.linalg.eigvalsh(covariance[:2, :2])[-1])))
    heading_sigma = max(0.05, float(np.sqrt(max(0, covariance[2, 2]))))
    counts = {kind: sum(edge.kind == kind for edge in slam.graph.edges)
              for kind in ('odometry', 'scan', 'loop', 'heading')}
    summary = {
        'source': str(source) if source is not None else None,
        'local_tracking_reanchors': slam.reanchors,
        'tracking_submap_keyframes': slam.submap_keyframes,
        'tracking_submap_matches': slam.submap_matches,
        'observability_ratio': slam.observability_ratio,
        'optimise_every_keyframes': slam.optimise_every_keyframes,
        'online_graph_optimisations': slam.online_optimisations,
        'frame': 'map', 'frame_origin': 'robot pose at first recorded observation',
        'samples': slam.samples, 'keyframes': len(records),
        'mapped_keyframes': sum(frame.mapped for frame in slam.keyframes),
        'odometry_only_keyframes': sum(not frame.mapped for frame in slam.keyframes),
        'constraints': counts, 'loop_candidates_checked': slam.loop_candidates,
        'final_timestamp_s': slam.last_timestamp,
        'final_pose': dict(zip(('x_m', 'y_m', 'theta_rad'), slam.pose.tolist())),
        'final_covariance_xytheta': covariance.tolist(),
        'uncertainty_note': 'Linearised graph approximation with configured noise, conditional on the fixed first pose; not calibrated ground-truth accuracy.',
        'localisation_initialisation': {'position_sigma_m': position_sigma, 'heading_sigma_rad': heading_sigma},
        'resolution_m': resolution, 'map_shape': [len(grid['data']), len(grid['data'][0])],
        'translation_step_m': slam.translation_step, 'rotation_step_rad': slam.rotation_step,
        'loop_closure_enabled': slam.loop_closure,
        'odometry_free_space_fallback': getattr(slam,'allow_odometry_mapping',False),
        'partial_scan_matches': sum(frame.status=='matched_partial' for frame in slam.keyframes),
        'manhattan_heading': (slam.heading_prior.summary()
                              if getattr(slam, 'heading_prior', None) is not None else None),
        'lidar': {'ray_angles_rad': slam.lidar.angles.tolist(),
                  'sensor_pose_robot': slam.lidar.sensor_pose.tolist(),
                  'min_range_m': slam.lidar.min_range, 'max_range_m': slam.lidar.max_range},
    }
    edges = [{'first': e.first, 'second': e.second, 'measurement': e.measurement.tolist(),
              'information': e.information.tolist(), 'kind': e.kind} for e in slam.graph.edges]
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    for name, value in [('map.json', grid), ('trajectory.json', records),
                        ('graph.json', edges), ('summary.json', summary)]:
        (directory / name).write_text(json.dumps(value, allow_nan=False, indent=2) + '\n', encoding='utf-8')
    if grid['observation_layers']>1:
        # High lidar likelihoods must use walls observed at the high plane.
        # Navigation still uses the conservative union saved in map.json.
        primary=build_map(slam,resolution,include_safety=False)
        (directory/'primary_lidar_map.json').write_text(json.dumps(primary,allow_nan=False,indent=2)+'\n',encoding='utf-8')
    return summary


def plot_run(directory, show=False):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    directory = Path(directory)
    grid = json.loads((directory / 'map.json').read_text())
    records = json.loads((directory / 'trajectory.json').read_text())
    cells = np.asarray(grid['data'])
    image = np.where(cells < 0, 0.55, 1 - cells)
    origin, resolution = grid['origin_xy_m'], grid['resolution_m']
    extent = [origin[0], origin[0] + cells.shape[1] * resolution,
              origin[1], origin[1] + cells.shape[0] * resolution]
    figure, axes = plt.subplots(figsize=(9, 7))
    axes.imshow(image, origin='lower', extent=extent, cmap='gray', vmin=0, vmax=1)
    poses = np.array([r['pose'] for r in records])
    odometry = np.array([r['odometry'] for r in records])
    axes.plot(odometry[:, 0], odometry[:, 1], '--', color='#d87c18', label='Wheel odometry')
    axes.plot(poses[:, 0], poses[:, 1], color='#007a9e', label='SLAM')
    axes.scatter(*poses[0, :2], marker='o', color='#198a36', label='Start')
    axes.scatter(*poses[-1, :2], marker='x', color='#bb2340', label='Last keyframe')
    axes.set(xlabel='Map x, metres', ylabel='Map y, metres', title='Learned occupancy map')
    axes.set_aspect('equal')
    axes.legend()
    figure.tight_layout()
    figure.savefig(directory / 'map.png', dpi=160)
    if show:
        plt.show()
    plt.close(figure)
