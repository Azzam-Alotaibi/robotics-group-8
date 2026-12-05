import numpy as np
from collections import OrderedDict
import hashlib

from .geometry import compose, scan_to_points, transform


class RasterCache:
    """Bounded exact integer-ray reuse; never cache probabilities or evidence."""
    def __init__(self, max_bytes=256*1024*1024):
        if type(max_bytes) is not int or max_bytes < 0:
            raise ValueError('Cache byte budget must be a nonnegative integer')
        self.max_bytes = max_bytes
        self.entries = OrderedDict()
        self.bytes = self.hits = self.misses = 0

    def get(self, key, signature):
        entry = self.entries.pop(key, None)
        if entry is not None:
            if entry[0] == signature:
                self.entries[key] = entry
                self.hits += 1
                return entry[1:]
            self.bytes -= entry[1].nbytes + entry[2].nbytes
        self.misses += 1
        return None

    def put(self, key, signature, free, occupied):
        old = self.entries.pop(key, None)
        if old is not None:
            self.bytes -= old[1].nbytes + old[2].nbytes
        size = free.nbytes + occupied.nbytes
        if size > self.max_bytes:
            return
        while self.entries and self.bytes + size > self.max_bytes:
            _, old = self.entries.popitem(last=False)
            self.bytes -= old[1].nbytes + old[2].nbytes
        free.setflags(write=False)
        occupied.setflags(write=False)
        self.entries[key] = (signature, free, occupied)
        self.bytes += size


def raster(start_cell, end_cells, hits, scan_matched, width):
    """Retain the existing deduplication and hit-over-free scan semantics."""
    records = np.unique(2 * (end_cells[:, 1] * width + end_cells[:, 0]) + hits)
    free, occupied = set(), set()
    for record in records.tolist():
        end_y, end_x = divmod(record // 2, int(width))
        hit = record % 2
        cells = list(ray_cells(start_cell, (end_x, end_y)))
        free.update(cells[:-1] if hit else cells)
        if hit and scan_matched:
            occupied.add(cells[-1])
    def coordinates(cells):
        return np.array(list(cells), dtype=np.intp).T if cells else np.empty((2, 0), dtype=np.intp)
    return coordinates(free - occupied), coordinates(occupied)


def ray_cells(start, end):
    x, y = map(int, start)
    x1, y1 = map(int, end)
    dx, dy = abs(x1 - x), -abs(y1 - y)
    sx, sy = (1 if x < x1 else -1), (1 if y < y1 else -1)
    error = dx + dy
    while True:
        yield x, y
        if x == x1 and y == y1:
            return
        twice = 2 * error
        if twice >= dy:
            error += dy
            x += sx
        if twice <= dx:
            error += dx
            y += sy


def build_map(slam, resolution=0.1, max_cells=4_000_000, include_safety=True, cache=None):
    if not np.isfinite(resolution) or resolution <= 0:
        raise ValueError('Map resolution must be finite and positive')
    scans, bounds = [], []
    for frame_index, (frame, pose) in enumerate(zip(slam.keyframes, slam.graph.poses)):
        if not frame.mapped and not getattr(slam,'allow_odometry_mapping',False):
            continue
        sensors=[(0,slam.lidar,frame.ranges)]
        if include_safety and getattr(frame,'safety_ranges',None) is not None:
            sensors.append((1,slam.safety_lidar,frame.safety_ranges))
        for layer,lidar,values in sensors:
            valid = np.isfinite(values) & (values >= lidar.min_range)
            ranges = values[valid]
            sensor = compose(pose, lidar.sensor_pose)
            ends = transform(scan_to_points(np.minimum(ranges, lidar.max_range), lidar.angles[valid]), sensor)
            hits = ranges < lidar.max_range
            if not len(ends):continue
            scans.append((frame_index,layer,sensor[:2], ends, hits, frame.mapped))
            bounds.extend((sensor[None, :2], ends))
    if not bounds:
        raise ValueError('No mapped scans')
    coordinates = np.vstack(bounds)
    origin = np.floor(coordinates.min(axis=0) / resolution) * resolution - resolution
    width, height = np.ceil((coordinates.max(axis=0) - origin) / resolution).astype(int) + 2
    if int(width) * int(height) > max_cells:
        raise ValueError('Occupancy map exceeds max_cells; increase resolution explicitly')
    layers=1+max(scan[1] for scan in scans)
    log_odds = np.zeros((layers,height, width))
    observed = np.zeros((layers,height, width), dtype=bool)
    for frame_index,layer,start, ends, hits, scan_matched in scans:
        start_cell = np.floor((start - origin) / resolution).astype(int)
        end_cells = np.floor((ends - origin) / resolution).astype(int)
        cells = None
        key = (frame_index, layer)
        if cache is not None:
            fingerprint = hashlib.sha256()
            # An expanded map changes its integer origin but need not change
            # any ray shape. Cache relative cells so that an origin shift alone
            # does not rasterise every retained scan again. Quantised relative
            # endpoints still invalidate genuinely changed scan geometry.
            for value in (end_cells-start_cell, hits):
                fingerprint.update(value.tobytes())
            fingerprint.update(bytes([bool(scan_matched)]))
            signature = fingerprint.digest()
            cells = cache.get(key, signature)
            if cells is not None:
                cells = tuple(coordinates+start_cell[:,None] for coordinates in cells)
        if cells is None:
            cells = raster(start_cell, end_cells, hits, scan_matched, width)
            if cache is not None:
                cache.put(key, signature, *(coordinates-start_cell[:,None] for coordinates in cells))
        # Each scan contributes once per cell; hit endpoints win over crossing rays.
        # Explicit dead-reckoning fallback clears only measured ray interiors,
        # at reduced evidence weight. It never adds unverified occupied hits.
        weight = 1.0 if scan_matched else .35
        for coordinates, evidence in ((cells[0], -0.7*weight), (cells[1], 0.9)):
            if coordinates.shape[1]:
                xs, ys = coordinates
                log_odds[layer,ys, xs] = np.clip(log_odds[layer,ys, xs] + evidence, -4, 4)
                observed[layer,ys, xs] = True
    # Log odds accumulate additively; the logistic function returns P(occupied).
    # A free ray above a shelf cannot clear an obstacle measured by the low
    # scanner. Each height accumulates its own evidence; occupied space at
    # either observed height is retained in the 2D collision projection.
    probabilities = np.max(np.where(observed, 1 / (1 + np.exp(-log_odds)), -1.0),axis=0)
    return {'schema_version': 1, 'frame': 'map', 'resolution_m': float(resolution),
            'origin_xy_m': origin.tolist(), 'origin_yaw_rad': 0.0,
            'row_order': 'bottom_to_top','observation_layers':layers,
            'data': np.round(probabilities, 6).tolist()}
