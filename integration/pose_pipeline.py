"""SLAM to frozen-map localisation handoff in one persistent map frame."""
import json
import math
from pathlib import Path

import numpy as np

from localisation import GridMap, GridMarkov, relative_motion
from slam import LidarModel, Slam
from slam.geometry import between, compose
from slam.io import save_run
from integration.localisation_health import LocalisationHealth


class PosePipeline:
    @staticmethod
    def measurement_map(directory):
        """Load the map at the primary scanner's height for its likelihoods."""
        directory=Path(directory)
        if (directory/'primary_lidar_map.json').exists():
            return GridMap.load(directory/'primary_lidar_map.json')
        data=json.loads((directory/'map.json').read_text())
        if data.get('observation_layers',1)>1:
            raise ValueError('This multi-height map lacks its primary lidar map; rebuild the frozen map.')
        return GridMap.load(directory/'map.json')

    def __init__(self, metadata, config):
        self.model = LidarModel.from_metadata(metadata)
        safety=metadata.get('safety_lidar')
        safety_model=LidarModel.from_metadata({**metadata,'lidar':safety}) if safety else None
        self.config = config
        self.condition_body_prior = config.get('condition_body_prior', False)
        if not isinstance(self.condition_body_prior, bool):
            raise ValueError('condition_body_prior must be boolean')
        self.body_support = None
        self.slam = Slam(self.model, max_keyframes=config.get('max_keyframes', 600),
                         safety_lidar=safety_model,
                         **config.get('slam', {}))
        self.mode = 'mapping'
        self.filter = None
        self.navigation_map = None
        self.filter_estimate = None
        self.pose = None
        self.last_scan_time = -math.inf
        self.filter_odometry = None
        self.last_odometry = None
        self.frozen_directory = None
        self.mapping_limit = False
        self.correction_hold_since = None
        self.correction_hold_distance = 0.
        self.correction_holds = 0
        self.correction_status = 'unconstrained'

        self.localisation_health = LocalisationHealth(**self.config.get('localisation_health', {}))

    def update(self, ranges, odometry, now, force=False,safety_ranges=None):
        """Call every simulation step with observed ranges and encoder odometry."""
        odometry = np.asarray(odometry, dtype=float)
        if not math.isfinite(now):
            raise ValueError('Simulation time must be finite')
        if odometry.shape != (3,) or not np.isfinite(odometry).all():
            raise ValueError('Odometry must be a finite pose')
        previous_odometry = self.last_odometry
        self.last_odometry = odometry.copy()
        if self.mode == 'mapping':
            if now > self.last_scan_time and (force or now - self.last_scan_time >= self.config.get('scan_period_s', .128) - 1e-9):
                # Stop mapping deliberately rather than crashing the motor owner.
                if len(self.slam.keyframes) >= self.slam.max_keyframes:
                    self.mapping_limit = True
                else:
                    self.slam.update(ranges, odometry, now,safety_ranges=safety_ranges)
                    self.last_scan_time = now
            if self.slam.keyframes:
                self.pose = compose(self.slam.graph.poses[-1], between(self.slam.keyframes[-1].odometry, odometry))
        else:
            self.localisation_health.advance(odometry, now)
            motion = relative_motion(self.filter_odometry, odometry)
            # Accumulate at least a cell/bin before histogram prediction. Tiny
            # repeated fractional shifts otherwise diffuse the belief while
            # its MAP cell stays behind the robot. Pending motion is propagated
            # continuously below, without altering or duplicating the belief.
            predicted = force or math.hypot(*motion[:2]) >= self.filter.map.resolution or abs(motion[2]) >= self.filter.bin_width
            if predicted:
                self.filter.predict(*motion)
                self.filter_odometry = odometry.copy()
                motion = np.zeros(3)
            if predicted or now-self.last_scan_time>=self.config.get('localisation_scan_period_s',.5)-1e-9:
                # Fresh scans also correct a stopped robot. Otherwise a poor
                # initial heading can cause a false live obstacle, stopping
                # motion and therefore preventing the update needed to fix it.
                # The belief stays at the last predicted odometry epoch: carry
                # pending motion in the sensor extrinsic during this update,
                # then propagate it once in the reported robot pose below.
                sensor_pose=compose(motion,self.model.sensor_pose)
                if self.condition_body_prior:
                    from integration.pose_support import condition_configuration
                    self.body_support = condition_configuration(
                        self.filter, self.navigation_map, motion)
                if self.condition_body_prior and self.body_support['status'] != 'conditioned':
                    # A tiny feasible remote mode must not be promoted into
                    # confidence. Preserve the belief and report no correction.
                    correction = {'status': 'configuration_support_conflict', 'used_beams': 0}
                    getattr(self.filter, 'local', self.filter).last_update = correction
                else:
                    correction = self.filter.correct(ranges,self.model.angles,self.model.min_range,
                                        self.model.max_range,sensor_pose)
                self.localisation_health.observe(correction)
                self.last_scan_time = now
                self.filter_estimate = self.filter.estimate()
            estimate = self.filter_estimate
            # Carry only unconsumed motion between gated filter updates.
            candidate = compose([estimate['x_m'], estimate['y_m'], estimate['theta_rad']],
                                relative_motion(self.filter_odometry, odometry))
            self.pose = self.constrain_correction(candidate, previous_odometry, odometry, now)
        return self.describe()

    def constrain_correction(self, candidate, previous_odometry, odometry, now):
        """Bound a correction hold to three seconds and 0.3 m of encoder travel.

        Never move the map or relax the full padded body. If a correction
        leaves known-free body space, retain continuous encoders only while
        that propagated body remains known free. A valid measurement pose
        immediately resumes normal reporting. Expiry restores the original
        estimate, where the unchanged planner can refuse movement.
        """
        from integration.footprint_search import known_footprint
        if self.navigation_map is None or known_footprint(self.navigation_map, candidate[:2], candidate[2]):
            self.correction_hold_since = None
            self.correction_hold_distance = 0.
            self.correction_status = 'accepted'
            return candidate
        if previous_odometry is None or self.pose is None:
            return candidate
        motion = between(previous_odometry, odometry)
        continuous = compose(self.pose, motion)
        if self.correction_hold_since is None:
            if not known_footprint(self.navigation_map, continuous[:2], continuous[2]):
                self.correction_status = 'no_known_free_continuation'
                return candidate
            self.correction_hold_since = now
            self.correction_hold_distance = 0.
        self.correction_hold_distance += math.hypot(*motion[:2])
        if (now-self.correction_hold_since <= 3. and self.correction_hold_distance <= .3 and
                known_footprint(self.navigation_map, continuous[:2], continuous[2])):
            self.correction_holds += 1
            self.correction_status = 'bounded_encoder_continuation'
            return continuous
        self.correction_status = 'hold_exhausted_or_unknown'
        return candidate

    def describe(self):
        result={'mode': self.mode, 'frame': 'map', 'pose': None if self.pose is None else
                dict(zip(('x_m', 'y_m', 'theta_rad'), map(float, self.pose))),
                'mapping_limit': self.mapping_limit}
        if self.filter_estimate is not None:
            active=getattr(self.filter,'local',self.filter)
            result['localisation_update']=dict(active.last_update)
            result['localisation_health']=self.localisation_health.describe()
            result['peak_probability']=self.filter_estimate.get('peak_probability')
            result['entropy_nats']=self.filter_estimate.get('entropy_nats')
            result['localisation_uncertainty']=self.filter_estimate.get('uncertainty')
        result['correction_guard'] = {'status':self.correction_status, 'held_steps':self.correction_holds}
        if self.body_support is not None:
            result['body_support'] = dict(self.body_support)
        return result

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
        navigation_map=GridMap.load(Path(destination)/'map.json')
        grid = self.measurement_map(destination)
        if 'tracking_window_m' in self.config:
            from integration.window_filter import WindowMarkov
            candidate = WindowMarkov(grid, window_m=self.config['tracking_window_m'],
                                     **self.config.get('filter', {}))
        else:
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
        self.navigation_map = navigation_map
        self.filter_estimate = candidate.estimate()
        self.filter_odometry = self.last_odometry.copy()
        self.frozen_directory = Path(destination)
        self.pose = final_pose
        self.mode = 'localising'
        self.correction_hold_since = None
        self.correction_hold_distance = 0.
        self.correction_holds = 0
        self.correction_status = 'unconstrained'
        self.localisation_health = LocalisationHealth(**self.config.get('localisation_health', {}))
        self.last_scan_time = -math.inf
        return handoff

    def resume(self, directory):
        """Resume at the saved physical checkpoint, never at an arbitrary spawn.

        The experiment runner restores the same physical start for both policies.
        A real/manual restart must restore that checkpoint separately.
        """
        directory = Path(directory)
        handoff = json.loads((directory/'handoff.json').read_text())
        navigation_map=GridMap.load(directory/'map.json')
        grid = self.measurement_map(directory)
        if 'tracking_window_m' in self.config:
            from integration.window_filter import WindowMarkov
            candidate = WindowMarkov(grid,window_m=self.config['tracking_window_m'],
                                     **self.config.get('filter',{}))
        else:
            candidate = GridMarkov(grid,**self.config.get('filter',{}))
        candidate.initialise(handoff['pose'],**handoff['initial_uncertainty'])
        self.filter, self.mode = candidate,'localising'
        self.correction_hold_since = None
        self.correction_hold_distance = 0.
        self.correction_holds = 0
        self.correction_status = 'unconstrained'
        self.navigation_map = navigation_map
        self.filter_estimate = candidate.estimate()
        self.filter_odometry = np.zeros(3)
        self.last_odometry = np.zeros(3)
        self.pose = np.array(handoff['pose'])
        self.frozen_directory = directory
        self.localisation_health = LocalisationHealth(**self.config.get('localisation_health', {}))
        self.last_scan_time = -math.inf
