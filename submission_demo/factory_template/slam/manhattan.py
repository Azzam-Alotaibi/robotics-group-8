"""Heading prior from wall directions, for buildings whose walls meet at right angles.

Scan matching compares each keyframe with the one before it, so a small heading
error is never seen again once it is in the chain. On a long straight corridor
that error turns into sideways position error (2 degrees over 80 m is almost
3 m). Walls in the factory run along two perpendicular axes, so every scan that
sees enough wall also says which way the map's axes point. We learn that axis
from the first few clear scans, then nudge each later keyframe toward it and
add a heading-only edge to the pose graph so optimisation keeps the correction.
"""
import math

import numpy as np

from .geometry import between
from .matching import surface_normals

QUARTER = math.pi / 2


def wall_direction(points, min_normals=60):
    """Dominant wall direction of one scan, folded into a quarter turn.

    Returns (angle, concentration). Concentration is 1 when every wall normal
    lies on the same pair of perpendicular axes and near 0 for clutter. Angle is
    None when the scan has too few wall points to say anything.
    """
    if len(points) < min_normals:
        return None, 0.0
    normals, valid = surface_normals(points)
    if valid.sum() < min_normals:
        return None, 0.0
    angles = np.arctan2(normals[valid, 1], normals[valid, 0])
    # Multiplying by four makes all four wall orientations the same angle.
    mean = np.mean(np.exp(4j * angles))
    return float(np.angle(mean) / 4), float(abs(mean))


def fold(angle):
    """Wrap into [-45, 45) degrees, since the axes repeat every quarter turn."""
    return (angle + QUARTER / 2) % QUARTER - QUARTER / 2


class HeadingPrior:
    def __init__(self, gain=0.1, min_concentration=0.85, max_offset_deg=3.0,
                 sigma_deg=2.0, seed_keyframes=5, persist_keyframes=15, persist_spread_deg=1.0):
        if (not 0 < gain <= 1 or not 0 < min_concentration <= 1
                or not max_offset_deg > 0 or not sigma_deg > 0
                or not isinstance(seed_keyframes, int) or seed_keyframes < 1
                or not isinstance(persist_keyframes, int) or persist_keyframes < 2
                or not persist_spread_deg > 0):
            raise ValueError('Invalid Manhattan heading settings')
        self.gain = gain
        self.min_concentration = min_concentration
        self.max_offset = math.radians(max_offset_deg)
        self.sigma = math.radians(sigma_deg)
        self.seed_keyframes = seed_keyframes
        self.persist_keyframes = persist_keyframes
        self.persist_spread = math.radians(persist_spread_deg)
        self.pending = []
        self.seed = []
        self.axis = None
        self.applied = 0
        self.rejected = 0
        self.recovered = 0

    def update(self, graph, index, points):
        """Correct the heading of keyframe `index` in place. Returns the offset used, or None."""
        direction, concentration = wall_direction(points)
        if direction is None or concentration < self.min_concentration:
            return None
        pose = graph.poses[index]
        seen = direction + pose[2]
        if self.axis is None:
            self.seed.append(seen)
            if len(self.seed) >= self.seed_keyframes:
                self.axis = float(np.angle(np.mean(np.exp(4j * np.array(self.seed)))) / 4)
            return None
        offset = fold(self.axis - seen)
        if abs(offset) > self.max_offset:
            # A single large offset is more likely a diagonal shelf or a misread
            # scan than drift. But a bad scan match can also turn the heading in
            # one step, and then every later scan disagrees by the same amount.
            # Only that case, a steady offset over many keyframes, is corrected.
            self.pending = (self.pending + [offset])[-self.persist_keyframes:]
            if (len(self.pending) < self.persist_keyframes
                    or np.ptp(self.pending) > self.persist_spread):
                self.rejected += 1
                return None
            self.recovered += 1
        else:
            self.pending = []
        pose = pose.copy()
        pose[2] += self.gain * offset
        graph.poses[index] = pose
        # Heading the walls give this keyframe, relative to the fixed first pose.
        # Position terms get zero information, so the edge only pulls on heading.
        first = graph.poses[0]
        measured = pose[2] + (1 - self.gain) * offset - first[2]
        information = np.diag([0.0, 0.0, 1 / self.sigma ** 2])
        graph.add_edge(0, index, np.r_[between(first, pose)[:2], measured],
                       (1, 1, 1), 'heading', information=information)
        self.applied += 1
        return offset

    def summary(self):
        return {'axis_rad': self.axis, 'corrections': self.applied, 'rejected': self.rejected,
                'steady_offsets_corrected': self.recovered,
                'gain': self.gain, 'min_concentration': self.min_concentration,
                'max_offset_rad': self.max_offset, 'sigma_rad': self.sigma}
