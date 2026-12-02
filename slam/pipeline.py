from dataclasses import dataclass

import numpy as np

from .geometry import between, compose, downsample, scan_to_points, transform
from .graph import PoseGraph
from .loop_search import LoopSearch
from .manhattan import HeadingPrior
from .matching import icp


def odometry_sigmas(motion):
    distance, turn = np.linalg.norm(motion[:2]), abs(motion[2])
    xy_sigma = 0.015 + 0.08 * distance + 0.02 * turn
    yaw_sigma = 0.008 + 0.08 * turn + 0.015 * distance
    return np.array([xy_sigma, xy_sigma, yaw_sigma])


@dataclass
class LidarModel:
    angles: np.ndarray
    min_range: float
    max_range: float
    sensor_pose: np.ndarray

    def __post_init__(self):
        self.angles = np.asarray(self.angles, dtype=float)
        self.sensor_pose = np.asarray(self.sensor_pose, dtype=float)
        if (self.angles.ndim != 1 or len(self.angles) < 2 or not np.isfinite(self.angles).all()
                or self.sensor_pose.shape != (3,) or not np.isfinite(self.sensor_pose).all()
                or not np.isfinite([self.min_range, self.max_range]).all()
                or not 0 <= self.min_range < self.max_range):
            raise ValueError('Invalid planar LiDAR geometry')

    @classmethod
    def from_metadata(cls, metadata, angle_convention='webots'):
        if (metadata.get('schema_version') != 1 or metadata.get('type') != 'metadata'
                or metadata.get('distance_unit') != 'm' or metadata.get('angle_unit') != 'rad'):
            raise ValueError('Expected schema-v1 metadata in metres and radians')
        lidar = metadata['lidar']
        n, fov = lidar['horizontal_resolution'], lidar['field_of_view_rad']
        if (lidar['number_of_layers'] != 1 or not isinstance(n, int) or n < 2
                or not np.isfinite(fov) or not 0 < fov <= 2 * np.pi):
            raise ValueError('Expected one planar LiDAR layer with valid resolution and field of view')
        if 'ray_angles_rad' in lidar:
            angles = np.asarray(lidar['ray_angles_rad'], dtype=float)
            if len(angles) != n:
                raise ValueError('Ray-angle count does not match LiDAR resolution')
        elif angle_convention == 'webots':
            # Webots R2025a WbLidar::updatePointCloud starts half a bin inside the FOV.
            angles = fov / 2 - (np.arange(n) + 0.5) * fov / n
        elif angle_convention == 'endpoints':
            angles = np.linspace(fov / 2, -fov / 2, n)
        else:
            raise ValueError('Unknown ray-angle convention')
        mount = np.asarray(lidar['mount_translation_m'], dtype=float)
        axis = np.asarray(lidar['mount_rotation_axis_angle'], dtype=float)
        if (mount.shape != (3,) or axis.shape != (4,)
                or not np.isfinite(mount).all() or not np.isfinite(axis).all()):
            raise ValueError('Invalid LiDAR mount transform')
        if axis[3] != 0 and not np.allclose(axis[:3], (0, 0, 1)):
            raise ValueError('Only a planar LiDAR mount is supported')
        return cls(angles, lidar['min_range_m'], lidar['max_range_m'], np.r_[mount[:2], axis[3]])

    def ranges(self, values):
        ranges = np.asarray(values, dtype=float)
        if ranges.shape != self.angles.shape:
            raise ValueError('Scan length does not match LiDAR resolution')
        return ranges

    def points(self, ranges):
        valid = np.isfinite(ranges) & (ranges >= self.min_range) & (ranges < self.max_range)
        points = transform(scan_to_points(ranges[valid], self.angles[valid]), self.sensor_pose)
        points = downsample(points)
        if len(points) > 400:
            points = points[np.linspace(0, len(points) - 1, 400, dtype=int)]
        return points


@dataclass
class Keyframe:
    timestamp: float
    odometry: np.ndarray
    ranges: np.ndarray
    points: np.ndarray
    mapped: bool
    status: str
    rmse: float | None
    overlap: float
    travel: float
    safety_ranges: np.ndarray | None = None


class Slam:
    def __init__(self, lidar, loop_closure=True, translation_step=0.08,
                 rotation_step=0.08, max_keyframes=600, allow_degenerate=False,
                 allow_odometry_mapping=False, reanchor_after_keyframes=None,
                 observability_ratio=.01,safety_lidar=None, manhattan_heading=None,
                 loop_search=None):
        if (not np.isfinite([translation_step, rotation_step]).all()
                or min(translation_step, rotation_step) <= 0
                or not isinstance(max_keyframes, int) or max_keyframes < 2):
            raise ValueError('Invalid keyframe limits')
        self.lidar = lidar
        self.safety_lidar=safety_lidar
        self.loop_closure = loop_closure
        self.translation_step = translation_step
        self.rotation_step = rotation_step
        self.max_keyframes = max_keyframes
        self.allow_degenerate = allow_degenerate
        self.allow_odometry_mapping = allow_odometry_mapping
        if reanchor_after_keyframes is not None and (
                not isinstance(reanchor_after_keyframes,int) or reanchor_after_keyframes<2):
            raise ValueError('Reanchor interval must be an integer of at least two keyframes')
        self.reanchor_after_keyframes=reanchor_after_keyframes
        self.reanchors=0
        if not np.isfinite(observability_ratio) or not 0<observability_ratio<1:
            raise ValueError('Observability ratio must be between zero and one')
        self.observability_ratio=observability_ratio
        # Off unless asked for: True for the default settings, or a dict of them.
        self.heading_prior = (None if not manhattan_heading else
                              HeadingPrior(**({} if manhattan_heading is True else manhattan_heading)))
        # Off unless asked for. Without it a loop is only looked for within 0.8 m
        # of the estimate, so drift beyond that can never be pulled back.
        self.loop_search = (None if not loop_search else
                            LoopSearch(**({} if loop_search is True else loop_search)))
        self.last_loop_travel = 0.0
        self.wide_loops = 0
        self.ambiguous_loops = 0
        self.graph = PoseGraph()
        self.keyframes = []
        self.reference = None
        self.last_timestamp = -np.inf
        self.last_odometry = None
        self.last_loop = -100
        self.travel = 0.0
        self.samples = 0
        self.loop_candidates = 0

    @property
    def pose(self):
        if not self.keyframes:
            raise ValueError('No observations have been processed')
        return compose(self.graph.poses[-1], between(self.keyframes[-1].odometry, self.last_odometry))

    def update(self, ranges, odometry, timestamp,safety_ranges=None):
        if safety_ranges is not None:
            if self.safety_lidar is None:raise ValueError('Safety scan has no sensor geometry')
            safety_ranges=self.safety_lidar.ranges(safety_ranges).copy()
        ranges = self.lidar.ranges(ranges)
        odometry = np.asarray(odometry, dtype=float)
        if odometry.shape != (3,) or not np.isfinite(odometry).all():
            raise ValueError('Odometry must contain three finite coordinates')
        if not np.isfinite(timestamp) or timestamp <= self.last_timestamp:
            raise ValueError('Scan timestamps must be finite and strictly increasing')
        motion = between(self.keyframes[-1].odometry, odometry) if self.keyframes else None
        needs_keyframe = (motion is None or np.linalg.norm(motion[:2]) >= self.translation_step
                          or abs(motion[2]) >= self.rotation_step
                          or (self.reference is None and len(self.lidar.points(ranges)) >= 20))
        if needs_keyframe and len(self.keyframes) >= self.max_keyframes:
            raise ValueError('SLAM keyframe limit reached; save this run or increase max_keyframes explicitly')
        if self.last_odometry is not None:
            self.travel += float(np.linalg.norm(odometry[:2] - self.last_odometry[:2]))
        self.last_odometry = odometry.copy()
        self.last_timestamp = float(timestamp)
        self.samples += 1
        if not needs_keyframe:
            return self.pose
        points = self.lidar.points(ranges)
        index = len(self.keyframes)
        prediction = np.zeros(3) if index == 0 else compose(self.graph.poses[-1], motion)
        pose = prediction.copy()
        mapped, status, rmse, overlap = False, 'too_few_points', None, 0.0
        if self.reference is None and len(points) >= 20:
            mapped, status = True, 'initialised'
        elif self.reference is not None:
            reference_pose = self.graph.poses[self.reference]
            initial = between(reference_pose, prediction)
            match = icp(points, self.keyframes[self.reference].points, initial,
                        allow_degenerate=self.allow_degenerate,
                        min_singular_ratio=self.observability_ratio)
            status, overlap = match.reason, match.overlap
            rmse = match.rmse if np.isfinite(match.rmse) else None
            if match.accepted:
                pose = compose(reference_pose, match.pose)
                mapped = True
                sigma = max(0.01, match.rmse)
                self.graph.add_edge(self.reference, index, match.pose,
                                    (sigma, sigma, max(0.006, sigma / 2)), 'scan',
                                    information=match.information)
        self.graph.poses.append(pose)
        if index:
            self.graph.add_edge(index - 1, index, motion, odometry_sigmas(motion), 'odometry')
        self.keyframes.append(Keyframe(float(timestamp), odometry.copy(), ranges.copy(), points,
                                      mapped, status, rmse, overlap, self.travel,safety_ranges))
        if (not mapped and len(points)>=20 and self.reanchor_after_keyframes is not None
                and self.reference is not None and index-self.reference>=self.reanchor_after_keyframes):
            # An old reference can lose all overlap after an open area. Start a
            # new local tracking reference on the existing odometry chain; do
            # not relocate the map frame or turn this rejected scan into a wall.
            self.reference=index
            self.reanchors+=1
            self.keyframes[-1].status='reanchor_'+status
        if mapped:
            self.reference = index
            if self.loop_closure and index % 5 == 0 and index - self.last_loop >= 15:
                self._close_loop(index)
            if self.heading_prior is not None:
                self.heading_prior.update(self.graph, index, points)
        return self.pose

    def _close_loop(self, index):
        current = self.keyframes[index]
        search = self.loop_search
        radius = 0.8 if search is None else search.radius(current.travel - self.last_loop_travel)
        candidates = []
        for old in range(max(0, index - 25)):
            reference = self.keyframes[old]
            if not reference.mapped or current.travel - reference.travel < 3.0:
                continue
            initial = between(self.graph.poses[old], self.graph.poses[index])
            if np.linalg.norm(initial[:2]) < radius and abs(initial[2]) < 0.8:
                candidates.append((float(np.linalg.norm(initial[:2])), old, initial))
        candidates.sort(key=lambda item: item[0])
        for _, old, initial in [c for c in candidates if c[0] < 0.8][:4]:
            self.loop_candidates += 1
            match = icp(current.points, self.keyframes[old].points, initial,
                        max_distance=0.5, min_overlap=0.8, max_rmse=0.025)
            if match.accepted and self._loop_checks_out(old, current, match):
                self._add_loops(index, [(old, match)])
                return
        if search is None or radius <= 0.8:
            return
        # Nothing within the usual window. Look further out, but only accept a
        # correction that two different old scans agree on: one good-looking
        # match can still be a similar corridor somewhere else.
        found = []
        for _, old, initial in candidates[:search.max_candidates]:
            self.loop_candidates += 1
            match = search.match(current.points, self.keyframes[old].points, initial, radius,
                                 max_distance=0.5, min_overlap=0.8, max_rmse=0.025)
            if match.reason == 'ambiguous':
                self.ambiguous_loops += 1
            if match.accepted and self._loop_checks_out(old, current, match):
                found.append((old, match, compose(self.graph.poses[old], match.pose)))
        for _, _, pose in found:
            agreeing = [(o, m) for o, m, p in found
                        if np.linalg.norm(p[:2] - pose[:2]) <= search.agreement_m]
            if len({o for o, _ in agreeing}) >= 2:
                self._add_loops(index, agreeing)
                self.wide_loops += 1
                return

    def _loop_checks_out(self, old, current, match):
        """Match back the other way; a real overlap gives the same pose both ways."""
        inverse = between(match.pose, np.zeros(3))
        reverse = icp(self.keyframes[old].points, current.points, inverse,
                      max_distance=0.5, min_overlap=0.8, max_rmse=0.025)
        cycle = compose(match.pose, reverse.pose)
        return reverse.accepted and np.linalg.norm(cycle[:2]) <= 0.04 and abs(cycle[2]) <= 0.04

    def _add_loops(self, index, matches):
        for old, match in matches:
            sigma = max(0.01, match.rmse)
            self.graph.add_edge(old, index, match.pose, (sigma, sigma, max(0.006, sigma / 2)), 'loop')
        self.graph.optimise()
        self.last_loop = index
        self.last_loop_travel = self.keyframes[index].travel

    def finish(self):
        if not any(frame.mapped for frame in self.keyframes):
            raise ValueError('No usable scans were recorded; a map cannot be built')
        self.graph.optimise()
        return self.pose
