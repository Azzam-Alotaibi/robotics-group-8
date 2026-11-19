"""SLAM to frozen-map localisation handoff in one persistent map frame."""
import json
import math
from pathlib import Path

import numpy as np

from localisation import GridMap, GridMarkov, relative_motion
from slam import LidarModel, Slam
from slam.geometry import between, compose
from slam.io import save_run


class PosePipeline:
    def __init__(self, metadata, config):
        self.model = LidarModel.from_metadata(metadata)
        self.config = config
        self.slam = Slam(self.model, max_keyframes=config.get('max_keyframes', 600))
        self.mode = 'mapping'
        self.filter = None
        self.pose = None
        self.last_scan_time = -math.inf
        self.filter_odometry = None
        self.last_odometry = None
        self.frozen_directory = None
        self.mapping_limit = False

    def update(self, ranges, odometry, now, force=False):
        """Call every simulation step with observed ranges and encoder odometry."""
        odometry = np.asarray(odometry, dtype=float)
        if odometry.shape != (3,) or not np.isfinite(odometry).all():
            raise ValueError('Odometry must be a finite pose')
        self.last_odometry = odometry.copy()
        if self.mode == 'mapping':
            if now > self.last_scan_time and (force or now - self.last_scan_time >= self.config.get('scan_period_s', .128) - 1e-9):
                # Stop mapping deliberately rather than crashing the motor owner.
                if len(self.slam.keyframes) >= self.slam.max_keyframes:
                    self.mapping_limit = True
                else:
                    self.slam.update(ranges, odometry, now)
                    self.last_scan_time = now
            if self.slam.keyframes:
                self.pose = compose(self.slam.graph.poses[-1], between(self.slam.keyframes[-1].odometry, odometry))
        else:
            motion = relative_motion(self.filter_odometry, odometry)
            # Accumulate at least a cell/bin before histogram prediction. Tiny
            # repeated fractional shifts otherwise diffuse the belief while
            # its MAP cell stays behind the robot. Pending motion is propagated
            # continuously below, without altering or duplicating the belief.
            if force or math.hypot(*motion[:2]) >= self.filter.map.resolution or abs(motion[2]) >= self.filter.bin_width:
                self.filter.predict(*motion)
                self.filter.correct(ranges, self.model.angles, self.model.min_range,
                                    self.model.max_range, self.model.sensor_pose)
                self.filter_odometry = odometry.copy()
                self.last_scan_time = now
            estimate = self.filter.estimate()
            # Carry only unconsumed motion between gated filter updates.
            self.pose = compose([estimate['x_m'], estimate['y_m'], estimate['theta_rad']],
                                relative_motion(self.filter_odometry, odometry))
        return self.describe()

    def describe(self):
        return {'mode': self.mode, 'frame': 'map', 'pose': None if self.pose is None else
                dict(zip(('x_m', 'y_m', 'theta_rad'), map(float, self.pose))),
                'mapping_limit': self.mapping_limit}

    def snapshot(self, destination, source=None):
        if self.mode != 'mapping':
            raise ValueError('The frozen map is already saved; mapping has stopped')
        return save_run(self.slam, destination, resolution=self.config.get('map_resolution_m', .2), source=source)

    def freeze(self, destination, source=None):
        """Call while stopped. Change mode only after loading and initialising succeeds.

        No silent map crop, pose relocation or fallback to simulator coordinates.
        """
        if self.mode != 'mapping' or self.last_odometry is None:
            raise ValueError('A running mapping session is required')
        summary = self.snapshot(destination, source)
        grid = GridMap.load(Path(destination) / 'map.json')
        candidate = GridMarkov(grid, **self.config.get('filter', {}))
        # Include motion since the most recent logged SLAM scan, if any.
        final_pose = compose(self.slam.pose, relative_motion(self.slam.last_odometry, self.last_odometry))
        uncertainty = summary['localisation_initialisation']
        candidate.initialise(final_pose, **uncertainty)
        # Checkpoint supports an explicit restart with the matching robot pose.
        handoff = {'frame': grid.frame, 'pose': final_pose.tolist(),
                   'odometry_at_handoff': self.last_odometry.tolist(),
                   'initial_uncertainty': uncertainty,
                   'note': 'Pose is in the learned map frame, not the Webots world frame.'}
        (Path(destination) / 'handoff.json').write_text(json.dumps(handoff, indent=2), encoding='utf-8')
        self.filter = candidate
        self.filter_odometry = self.last_odometry.copy()
        self.frozen_directory = Path(destination)
        self.pose = final_pose
        self.mode = 'localising'
        return handoff
