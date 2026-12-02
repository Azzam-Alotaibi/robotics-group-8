"""Histogram Bayes filter over (y cell, x cell, heading bin).

Only a fixed map, odometry and sensor observations enter the estimator.
NumPy accelerates array operations; prediction and correction are implemented here.
"""

import heapq
import json
import math
from pathlib import Path

import numpy as np


def wrap_angle(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def relative_motion(previous, current):
    """Express an odometry pose change in the previous robot frame (metres/radians)."""
    x0, y0, a0 = previous
    x1, y1, a1 = current
    dx, dy = x1 - x0, y1 - y0
    c, s = math.cos(a0), math.sin(a0)
    return c * dx + s * dy, -s * dx + c * dy, float(wrap_angle(a1 - a0))


def _shift(array, amount, axis, circular=False):
    """Integer shift, discarding mass outside a spatial boundary."""
    result = np.roll(array, amount, axis=axis)
    if not circular and amount:
        cut = [slice(None)] * array.ndim
        cut[axis] = slice(0, amount) if amount > 0 else slice(amount, None)
        result[tuple(cut)] = 0.0
    return result


def _fractional_shift(array, amount, axis, circular=False):
    lower = math.floor(amount)
    fraction = amount - lower
    return ((1.0 - fraction) * _shift(array, lower, axis, circular)
            + fraction * _shift(array, lower + 1, axis, circular))


def _blur(array, sigma, axis, circular=False):
    if sigma < 1e-6:
        return array
    radius = max(1, int(math.ceil(3 * sigma)))
    offsets = np.arange(-radius, radius + 1)
    weights = np.exp(-0.5 * (offsets / sigma) ** 2)
    weights /= weights.sum()
    result = np.zeros_like(array)
    for offset, weight in zip(offsets, weights):
        result += weight * _shift(array, int(offset), axis, circular)
    return result


def _obstacle_distances(occupied, resolution):
    """Eight-neighbour chamfer distance in metres, used by the likelihood field.

    This grid approximation slightly overestimates Euclidean distance. It avoids
    a SciPy dependency and is built once, when the map is loaded.
    """
    if not occupied.any():
        return np.full(occupied.shape,np.inf)
    # Exact linear-time EDT is important for repeatedly rebuilt factory maps.
    # Keep the original NumPy-only fallback for standalone localisation users.
    try:
        from scipy.ndimage import distance_transform_edt
        return distance_transform_edt(~occupied)*resolution
    except ImportError:
        pass
    h, w = occupied.shape
    distance = np.full((h, w), np.inf)
    queue = []
    for y, x in np.argwhere(occupied):
        distance[y, x] = 0.0
        queue.append((0.0, int(y), int(x)))
    heapq.heapify(queue)
    neighbours = [(dy, dx, resolution * math.hypot(dx, dy))
                  for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dx or dy]
    while queue:
        value, y, x = heapq.heappop(queue)
        if value > distance[y, x]:
            continue
        for dy, dx, cost in neighbours:
            yy, xx = y + dy, x + dx
            if 0 <= yy < h and 0 <= xx < w and value + cost < distance[yy, xx]:
                distance[yy, xx] = value + cost
                heapq.heappush(queue, (value + cost, yy, xx))
    return distance


class GridMap:
    """Row zero is the lowest map y; origin is the grid's bottom-left corner.

    Data values are occupancy probabilities in [0, 1], or -1 for unknown.
    Map axes have zero yaw. Rotate/resample an externally rotated grid first.
    """

    def __init__(self, data, resolution_m, origin_xy_m=(0.0, 0.0), frame="map", require_occupied=True):
        self.data = np.asarray(data, dtype=float)
        self.resolution = float(resolution_m)
        self.origin = np.asarray(origin_xy_m, dtype=float)
        self.frame = str(frame)
        if self.data.ndim != 2 or not self.data.size:
            raise ValueError("Map data must be a non-empty rectangular 2D array")
        if not np.isfinite(self.data).all() or not np.all(
                (self.data == -1) | ((self.data >= 0) & (self.data <= 1))):
            raise ValueError("Map cells must be -1 (unknown) or probabilities in [0, 1]")
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("Map resolution must be finite and positive")
        if self.origin.shape != (2,) or not np.isfinite(self.origin).all():
            raise ValueError("Map origin must contain two finite coordinates")
        self.height, self.width = self.data.shape
        self.free = (self.data >= 0) & (self.data <= 0.35)
        self.occupied = self.data >= 0.65
        if not self.free.any() or (require_occupied and not self.occupied.any()):
            raise ValueError("Map needs both known free cells and occupied cells")
        self.distance = _obstacle_distances(self.occupied, self.resolution)

    @classmethod
    def load(cls, path):
        value = json.loads(Path(path).read_text(encoding="utf-8"))
        if value.get("schema_version") != 1:
            raise ValueError("Expected occupancy-map schema_version 1")
        if value.get("row_order") != "bottom_to_top":
            raise ValueError("Expected explicit row_order: bottom_to_top")
        if value.get("origin_yaw_rad", 0.0) != 0:
            raise ValueError("Rotated grid origins must be resampled before loading")
        return cls(value["data"], value["resolution_m"], value["origin_xy_m"], value["frame"])

    def save(self, path):
        Path(path).write_text(json.dumps({
            "schema_version": 1, "frame": self.frame,
            "resolution_m": self.resolution, "origin_xy_m": self.origin.tolist(),
            "origin_yaw_rad": 0.0, "row_order": "bottom_to_top",
            "data": self.data.tolist(),
        }, indent=2) + "\n", encoding="utf-8")


class GridMarkov:
    """Discrete motion prediction followed by a LiDAR likelihood-field update."""

    def __init__(self, grid, heading_bins=36, sensor_sigma_m=0.20,
                 max_beams=24, translation_noise=0.10, rotation_noise=0.10,
                 robot_radius_m=0.0, max_states=2_000_000, beam_skip=False,
                 surface_depth_m=0.0, evidence_weight=1.0, local_mean_m=0.0,
                 replace_still_scans=False, beam_support_rescue=False,
                 hold_weak_axis_m=0.0, hold_spread_cap_m=0.0):
        if not isinstance(heading_bins, int) or heading_bins < 4:
            raise ValueError("heading_bins must be an integer >= 4")
        if not isinstance(max_beams, int) or max_beams < 1:
            raise ValueError("max_beams must be a positive integer")
        values = (sensor_sigma_m, translation_noise, rotation_noise, robot_radius_m)
        if not all(math.isfinite(v) for v in values) or sensor_sigma_m <= 0 or min(values[1:]) < 0:
            raise ValueError("Noise and radius parameters must be finite and non-negative")
        if grid.data.size * heading_bins > max_states:
            raise ValueError("Grid exceeds max_states; crop or coarsen the SLAM map explicitly")
        self.map = grid
        self.bin_width = 2 * math.pi / heading_bins
        self.headings = np.arange(heading_bins) * self.bin_width - math.pi
        self.sensor_sigma = sensor_sigma_m
        self.max_beams = max_beams
        if not isinstance(beam_skip,bool):raise ValueError('beam_skip must be boolean')
        self.beam_skip=beam_skip
        if not isinstance(beam_support_rescue,bool):
            raise ValueError('beam_support_rescue must be boolean')
        self.beam_support_rescue=beam_support_rescue
        if not isinstance(replace_still_scans, bool):
            raise ValueError('replace_still_scans must be boolean')
        # A robot that has not moved is looking at the same walls again. Each
        # scan was multiplied in as new evidence, so a paused robot kept
        # sharpening its belief on one view and, in a long corridor, slid
        # towards whichever spot that view happened to fit best. With this on,
        # a scan taken without motion since the last one replaces it.
        self.replace_still_scans = replace_still_scans
        self.still_prior = None
        self.mismatch_travel = 0.
        # In a long featureless corridor a scan says nothing about how far
        # along it the robot is, yet small fits to the walls kept sliding the
        # belief backwards. Once the belief is this wide along one axis and a
        # scan barely narrows it there, the scan may not move it along that
        # axis; odometry alone carries it. Zero turns this off.
        if not math.isfinite(hold_weak_axis_m) or hold_weak_axis_m < 0:
            raise ValueError('hold_weak_axis_m must be finite and non-negative')
        self.hold_weak_axis = hold_weak_axis_m
        # Every fractional shift in predict smears the belief a little, so
        # with nothing to narrow it the held spread keeps growing. Along the
        # held axis it is kept at or below this width; odometry is good to
        # well under that over a corridor. Zero means no cap.
        if not math.isfinite(hold_spread_cap_m) or hold_spread_cap_m < 0:
            raise ValueError('hold_spread_cap_m must be finite and non-negative')
        self.hold_cap = float(hold_spread_cap_m)
        if (not all(math.isfinite(v) for v in (surface_depth_m, evidence_weight, local_mean_m))
                or surface_depth_m < 0 or not 0 < evidence_weight <= 1 or local_mean_m < 0):
            raise ValueError('Invalid surface depth, evidence weight or local mean radius')
        # A wall is one cell thick in the learned map and the cell behind it was
        # never observed. A return that lands there, a few centimetres past the
        # mapped surface, is still a return from that wall. Counting it as
        # unexplained draws the estimate toward places where the map happens to
        # be known on both sides of a wall.
        self.near_surface = grid.distance <= surface_depth_m if surface_depth_m > 0 else None
        # Neighbouring beams hit the same wall and share the same map error, so
        # they are not independent. A weight below one stops a one-cell map
        # offset from outvoting odometry where the scan cannot fix the position.
        self.evidence_weight = evidence_weight
        self.local_mean = local_mean_m
        self.translation_noise = translation_noise
        self.rotation_noise = rotation_noise
        self.valid = grid.free & (grid.distance > robot_radius_m)
        if not self.valid.any():
            raise ValueError("No free pose cells remain after applying robot radius")
        self.x = grid.origin[0] + (np.arange(grid.width)[None, :, None] + 0.5) * grid.resolution
        self.y = grid.origin[1] + (np.arange(grid.height)[:, None, None] + 0.5) * grid.resolution
        self.cos = np.cos(self.headings)[None, None, :]
        self.sin = np.sin(self.headings)[None, None, :]
        self.belief = np.broadcast_to(self.valid[:, :, None],
                                     (grid.height, grid.width, heading_bins)).astype(float).copy()
        self.belief /= self.belief.sum()
        self.last_update = {"status": "initialised", "used_beams": 0}

    def initialise(self, pose, position_sigma_m=0.35, heading_sigma_rad=0.25):
        """Use the SLAM handoff pose and explicit uncertainty, in the MAP frame."""
        if len(pose) != 3 or not np.isfinite(pose).all():
            raise ValueError("Initial pose must contain finite x, y, heading")
        if not all(math.isfinite(s) and s > 0 for s in (position_sigma_m, heading_sigma_rad)):
            raise ValueError("Initial standard deviations must be positive")
        gx = math.floor((pose[0] - self.map.origin[0]) / self.map.resolution)
        gy = math.floor((pose[1] - self.map.origin[1]) / self.map.resolution)
        if not (0 <= gy < self.map.height and 0 <= gx < self.map.width and self.valid[gy, gx]):
            raise ValueError("Initial pose must lie in a known free, valid map cell")
        squared = ((self.x - pose[0]) ** 2 + (self.y - pose[1]) ** 2) / position_sigma_m ** 2
        squared = squared + (wrap_angle(self.headings - pose[2])[None, None, :] / heading_sigma_rad) ** 2
        logp = -0.5 * squared
        logp[~np.broadcast_to(self.valid[:, :, None], logp.shape)] = -np.inf
        self.belief = np.exp(logp - np.max(logp))
        self.belief /= self.belief.sum()
        self.still_prior = None

    def predict(self, forward_m, left_m, yaw_rad):
        """Motion is relative to the previous robot pose, never world ground truth."""
        if not np.isfinite([forward_m, left_m, yaw_rad]).all():
            raise ValueError("Motion must be finite")
        yaw_rad = float(wrap_angle(yaw_rad))
        travel = math.hypot(forward_m, left_m)
        self.mismatch_travel += travel
        if travel == 0 and yaw_rad == 0:
            return
        proposed = np.zeros_like(self.belief)
        for k, heading in enumerate(self.headings):
            dx = (forward_m * math.cos(heading) - left_m * math.sin(heading)) / self.map.resolution
            dy = (forward_m * math.sin(heading) + left_m * math.cos(heading)) / self.map.resolution
            layer = _fractional_shift(self.belief[:, :, k], dx, 1)
            proposed[:, :, k] = _fractional_shift(layer, dy, 0)
        proposed = _fractional_shift(proposed, yaw_rad / self.bin_width, 2, circular=True)
        # Minimum diffusion applies only when motion occurs. Parameters express
        # uncertainty; they do not inject synthetic noise into the measurements.
        pos_sigma = self.translation_noise * (travel + 0.1 * abs(yaw_rad))
        angle_sigma = self.rotation_noise * (abs(yaw_rad) + 0.1 * travel)
        proposed = _blur(proposed, pos_sigma / self.map.resolution, 0)
        proposed = _blur(proposed, pos_sigma / self.map.resolution, 1)
        proposed = _blur(proposed, angle_sigma / self.bin_width, 2, circular=True)
        proposed *= self.valid[:, :, None]
        total = proposed.sum()
        if not np.isfinite(total) or total <= 0:
            raise RuntimeError("Motion removed all valid belief: check map, frame, or odometry jump")
        self.belief = proposed / total
        self.still_prior = None

    def correct(self, ranges_m, angles_rad, min_range_m, max_range_m,
                sensor_pose=(0.0, 0.0, 0.0)):
        """Angles are in the sensor frame, CCW from forward +x.

        Null, NaN, infinity and maximum-range returns are ignored, not obstacles.
        A hit/random mixture limits individual outliers. This endpoint model does
        not check visibility along each ray; it is an approximation to a beam model.
        """
        ranges = np.asarray(ranges_m, dtype=float)
        angles = np.asarray(angles_rad, dtype=float)
        if ranges.ndim != 1 or ranges.shape != angles.shape:
            raise ValueError("Ranges and angles must be equal-length 1D arrays")
        if not (math.isfinite(min_range_m) and math.isfinite(max_range_m)
                and 0 <= min_range_m < max_range_m):
            raise ValueError("Invalid LiDAR range limits")
        if len(sensor_pose) != 3 or not np.isfinite(sensor_pose).all():
            raise ValueError("sensor_pose must be finite x, y, yaw relative to the robot")
        valid = np.flatnonzero(np.isfinite(ranges) & np.isfinite(angles)
                               & (ranges >= min_range_m) & (ranges < max_range_m))
        if not len(valid):
            self.last_update = {"status": "no_valid_hits", "used_beams": 0}
            return self.last_update
        indices = valid[np.linspace(0, len(valid) - 1, min(self.max_beams, len(valid)), dtype=int)]
        log_likelihood = np.zeros_like(self.belief)
        # Only a concentrated tracking prior can identify unexpected short
        # returns. Broad initial/global beliefs retain all observations.
        yy,xx,kk=np.unravel_index(np.argmax(self.belief),self.belief.shape)
        local=((self.x-self.x[0,xx,0])**2+(self.y-self.y[yy,0,0])**2<=.5**2)
        local=local & (np.abs(wrap_angle(self.headings-self.headings[kk]))[None,None,:]<=math.pi/6)
        reliable=self.beam_skip and float(self.belief[local].sum())>=.8
        used=skipped=0
        sx, sy, sa = sensor_pose
        if reliable and self.beam_support_rescue:
            # Uniform subsampling can miss a small visible piece of mapped
            # wall. Screen remaining observed hits at the prior peak, then
            # subject extra candidates to the SAME belief-agreement gate below.
            # No new pose mass, weaker threshold, or synthetic hit is added.
            heading=self.headings[kk]
            bx=sx+ranges[valid]*np.cos(angles[valid]+sa)
            by=sy+ranges[valid]*np.sin(angles[valid]+sa)
            ex=self.x[0,xx,0]+bx*math.cos(heading)-by*math.sin(heading)
            ey=self.y[yy,0,0]+bx*math.sin(heading)+by*math.cos(heading)
            ix=np.floor((ex-self.map.origin[0])/self.map.resolution).astype(int)
            iy=np.floor((ey-self.map.origin[1])/self.map.resolution).astype(int)
            inside=(ix>=0)&(ix<self.map.width)&(iy>=0)&(iy<self.map.height)
            ix=np.clip(ix,0,self.map.width-1);iy=np.clip(iy,0,self.map.height-1)
            known=self.map.data[iy,ix]>=0
            if self.near_surface is not None:known |= self.near_surface[iy,ix]
            supported=inside&known&(self.map.distance[iy,ix]<=max(.3,1.5*self.sensor_sigma))
            selected=np.isin(valid,indices)
            if np.count_nonzero(supported&selected)<min(6,len(indices)):
                extra=valid[supported&~selected]
                if len(extra):
                    extra=extra[np.linspace(0,len(extra)-1,min(self.max_beams,len(extra)),dtype=int)]
                    indices=np.r_[indices,extra]
        for i in indices:
            if used>=self.max_beams:break
            bx = sx + ranges[i] * math.cos(angles[i] + sa)
            by = sy + ranges[i] * math.sin(angles[i] + sa)
            ex = self.x + bx * self.cos - by * self.sin
            ey = self.y + bx * self.sin + by * self.cos
            ix = np.floor((ex - self.map.origin[0]) / self.map.resolution).astype(int)
            iy = np.floor((ey - self.map.origin[1]) / self.map.resolution).astype(int)
            inside = (ix >= 0) & (ix < self.map.width) & (iy >= 0) & (iy < self.map.height)
            ix = np.clip(ix, 0, self.map.width - 1)
            iy = np.clip(iy, 0, self.map.height - 1)
            known = inside & (self.map.data[iy, ix] >= 0)
            if self.near_surface is not None:
                known |= inside & self.near_surface[iy, ix]
            if reliable:
                agreement=float(np.sum(self.belief*(known & (self.map.distance[iy,ix]<=max(.3,1.5*self.sensor_sigma)))))
                if agreement<.3:
                    skipped+=1
                    continue
            used+=1
            hit = np.exp(-0.5 * (self.map.distance[iy, ix] / self.sensor_sigma) ** 2)
            # Unknown/out-of-map endpoints supply no matching evidence.
            likelihood = 0.9 * hit * known + 0.1 / max_range_m
            log_likelihood += np.log(likelihood)
        if skipped <= used:
            self.mismatch_travel = 0.
        if reliable and skipped > used and self.mismatch_travel >= .5:
            self.beam_skip = False
            try:
                return self.correct(ranges_m, angles_rad, min_range_m, max_range_m, sensor_pose)
            finally:
                self.beam_skip = True
        if reliable and used<min(6,len(indices)):
            self.last_update={'status':'sensor_mismatch','used_beams':0,'skipped_beams':skipped}
            return self.last_update
        prior = self.belief
        if self.replace_still_scans:
            if self.still_prior is None:
                self.still_prior = self.belief
            prior = self.still_prior
        with np.errstate(divide="ignore"):
            log_posterior = np.log(prior) + self.evidence_weight * log_likelihood
        peak = np.max(log_posterior)
        if not np.isfinite(peak):
            raise RuntimeError("Invalid posterior")
        posterior = np.exp(log_posterior - peak)
        before = self.belief
        self.belief = posterior / posterior.sum()
        if self.hold_weak_axis > 0:
            self._hold_weak_axis(before, prior, log_likelihood)
        self.last_update = {"status": "corrected", "used_beams": used,"skipped_beams":skipped}
        return self.last_update

    def _moments(self, belief):
        spatial = belief.sum(axis=2)
        xs, ys = self.x[0, :, 0], self.y[:, 0, 0]
        px, py = spatial.sum(axis=0), spatial.sum(axis=1)
        mx, my = float(np.dot(px, xs)), float(np.dot(py, ys))
        xx = float(np.dot(px, (xs - mx) ** 2))
        yy = float(np.dot(py, (ys - my) ** 2))
        xy = float(np.sum(spatial * (ys - my)[:, None] * (xs - mx)[None, :]))
        return np.array([mx, my]), np.array([[xx, xy], [xy, yy]])

    def _hold_weak_axis(self, before, prior, log_likelihood):
        """Keep a scan from moving the belief along a grid axis it cannot see.

        Only for a belief spread mostly along x or y, as in a straight
        corridor. If the scan leaves that spread wide, the evidence is
        averaged along the axis, so it still fixes the cross position and
        heading but no longer shifts the belief along the corridor.
        """
        mean0, cov0 = self._moments(before)
        values, vectors = np.linalg.eigh(cov0)
        spread0, axis = math.sqrt(max(values[-1], 0.)), vectors[:, -1]
        if spread0 < self.hold_weak_axis or max(abs(axis)) < math.cos(math.radians(15)):
            return
        grid_axis = 1 if abs(axis[0]) >= abs(axis[1]) else 0
        _, cov1 = self._moments(self.belief)
        # In the logged corridor one scan left the spread at 0.98-1.01 of
        # what it was; a real feature along the corridor narrows it clearly.
        if math.sqrt(max(cov1[1 - grid_axis, 1 - grid_axis], 0.)) < .9 * spread0:
            return
        weights = prior.sum(axis=grid_axis, keepdims=True)
        with np.errstate(invalid="ignore", divide="ignore"):
            flat = np.where(weights > 0, (prior * log_likelihood).sum(axis=grid_axis, keepdims=True) / weights, 0.)
        with np.errstate(divide="ignore"):
            log_posterior = np.log(prior) + self.evidence_weight * np.broadcast_to(flat, prior.shape)
        peak = np.max(log_posterior)
        if not np.isfinite(peak):
            return
        posterior = np.exp(log_posterior - peak)
        if 0 < self.hold_cap < spread0:
            # Keep the spread along the corridor from growing past the cap:
            # a Gaussian of this width brings a spread of spread0 down to it.
            width = 1. / math.sqrt(1. / self.hold_cap ** 2 - 1. / spread0 ** 2)
            centre = float(mean0[1 - grid_axis])
            coords = self.x[0, :, 0] if grid_axis == 1 else self.y[:, 0, 0]
            weight = np.exp(-0.5 * ((coords - centre) / width) ** 2)
            posterior = posterior * (weight[None, :, None] if grid_axis == 1 else weight[:, None, None])
        self.belief = posterior / posterior.sum()

    def uncertainty(self):
        """Spread of discrete hypotheses, not a calibrated pose-error bound.

        Marginals avoid allocating another full x/y/heading tensor. Position
        moments describe all modes; their mean is never used to drive the robot.
        Circular heading statistics handle the -pi/pi boundary.
        """
        spatial = self.belief.sum(axis=2)
        heading = self.belief.sum(axis=(0, 1))
        xs, ys = self.x[0, :, 0], self.y[:, 0, 0]
        dx = xs - float(np.dot(spatial.sum(axis=0), xs))
        dy = ys - float(np.dot(spatial.sum(axis=1), ys))
        xx = max(0.0, float(np.dot(spatial.sum(axis=0), dx * dx)))
        yy = max(0.0, float(np.dot(spatial.sum(axis=1), dy * dy)))
        xy = float(np.sum(spatial * dy[:, None] * dx[None, :]))
        covariance = np.array([[xx, xy], [xy, yy]])
        major = max(0.0, float(np.linalg.eigvalsh(covariance)[-1]))
        resultant = float(np.clip(math.hypot(float(np.dot(heading, np.cos(self.headings))),
                                            float(np.dot(heading, np.sin(self.headings)))), 0, 1))
        # A uniform or balanced opposite-heading belief has no useful mean
        # direction; null avoids non-standard JSON Infinity in its circular SD.
        heading_sd = None if resultant <= 1e-12 else math.sqrt(max(0.0, -2 * math.log(resultant)))
        return {"position_covariance_m2": covariance.tolist(),
                "position_std_m": math.sqrt(xx + yy),
                "position_major_std_m": math.sqrt(major),
                "heading_resultant": resultant,
                "heading_circular_std_rad": heading_sd,
                "resolution_m": self.map.resolution,
                "heading_bin_width_rad": self.bin_width}

    def estimate(self):
        """Return the MAP hypothesis, not a mean that could fall between modes."""
        y, x, k = np.unravel_index(np.argmax(self.belief), self.belief.shape)
        positive = self.belief[self.belief > 0]
        px, py, heading = float(self.x[0, x, 0]), float(self.y[y, 0, 0]), float(self.headings[k])
        if self.local_mean > 0:
            # Mean of the belief around the most likely cell only, so a second
            # mode elsewhere never pulls the estimate between two hypotheses.
            reach = math.ceil(self.local_mean / self.map.resolution)
            y0, y1 = max(0, y - reach), min(self.map.height, y + reach + 1)
            x0, x1 = max(0, x - reach), min(self.map.width, x + reach + 1)
            offsets = np.arange(-2, 3)
            patch = self.belief[y0:y1, x0:x1][:, :, (k + offsets) % len(self.headings)]
            mass = patch.sum()
            px = float(np.sum(patch.sum(axis=(0, 2)) * self.x[0, x0:x1, 0]) / mass)
            py = float(np.sum(patch.sum(axis=(1, 2)) * self.y[y0:y1, 0, 0]) / mass)
            turn = np.sum(patch.sum(axis=(0, 1)) * offsets) / mass * self.bin_width
            heading = float(wrap_angle(self.headings[k] + turn))
        return {"x_m": px, "y_m": py,
                "theta_rad": heading, "frame": self.map.frame,
                "peak_probability": float(self.belief[y, x, k]),
                "entropy_nats": float(-np.sum(positive * np.log(positive))),
                "uncertainty": self.uncertainty()}
