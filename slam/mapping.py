import numpy as np

from .geometry import compose, scan_to_points, transform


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


def build_map(slam, resolution=0.1, max_cells=4_000_000):
    if not np.isfinite(resolution) or resolution <= 0:
        raise ValueError('Map resolution must be finite and positive')
    scans, bounds = [], []
    lidar = slam.lidar
    for frame, pose in zip(slam.keyframes, slam.graph.poses):
        if not frame.mapped:
            continue
        valid = np.isfinite(frame.ranges) & (frame.ranges >= lidar.min_range)
        ranges = frame.ranges[valid]
        sensor = compose(pose, lidar.sensor_pose)
        ends = transform(scan_to_points(np.minimum(ranges, lidar.max_range), lidar.angles[valid]), sensor)
        hits = ranges < lidar.max_range
        scans.append((sensor[:2], ends, hits))
        bounds.extend((sensor[None, :2], ends))
    if not bounds:
        raise ValueError('No mapped scans')
    coordinates = np.vstack(bounds)
    origin = np.floor(coordinates.min(axis=0) / resolution) * resolution - resolution
    width, height = np.ceil((coordinates.max(axis=0) - origin) / resolution).astype(int) + 2
    if int(width) * int(height) > max_cells:
        raise ValueError('Occupancy map exceeds max_cells; increase resolution explicitly')
    log_odds = np.zeros((height, width))
    observed = np.zeros((height, width), dtype=bool)
    for start, ends, hits in scans:
        start_cell = np.floor((start - origin) / resolution).astype(int)
        end_cells = np.floor((ends - origin) / resolution).astype(int)
        free, occupied = set(), set()
        for end_cell, hit in zip(end_cells, hits):
            cells = list(ray_cells(start_cell, end_cell))
            free.update(cells[:-1] if hit else cells)
            if hit:
                occupied.add(cells[-1])
        # Each scan contributes once per cell; hit endpoints win over crossing rays.
        for cells, evidence in ((free - occupied, -0.7), (occupied, 0.9)):
            if cells:
                xs, ys = np.array(list(cells)).T
                log_odds[ys, xs] = np.clip(log_odds[ys, xs] + evidence, -4, 4)
                observed[ys, xs] = True
    # Log odds accumulate additively; the logistic function returns P(occupied).
    probabilities = np.where(observed, 1 / (1 + np.exp(-log_odds)), -1.0)
    return {'schema_version': 1, 'frame': 'map', 'resolution_m': float(resolution),
            'origin_xy_m': origin.tolist(), 'origin_yaw_rad': 0.0,
            'row_order': 'bottom_to_top', 'data': np.round(probabilities, 6).tolist()}
