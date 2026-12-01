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


def build_map(slam, resolution=0.1, max_cells=4_000_000, include_safety=True):
    if not np.isfinite(resolution) or resolution <= 0:
        raise ValueError('Map resolution must be finite and positive')
    scans, bounds = [], []
    for frame, pose in zip(slam.keyframes, slam.graph.poses):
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
            scans.append((layer,sensor[:2], ends, hits, frame.mapped))
            bounds.extend((sensor[None, :2], ends))
    if not bounds:
        raise ValueError('No mapped scans')
    coordinates = np.vstack(bounds)
    origin = np.floor(coordinates.min(axis=0) / resolution) * resolution - resolution
    width, height = np.ceil((coordinates.max(axis=0) - origin) / resolution).astype(int) + 2
    if int(width) * int(height) > max_cells:
        raise ValueError('Occupancy map exceeds max_cells; increase resolution explicitly')
    layers=1+max(scan[0] for scan in scans)
    log_odds = np.zeros((layers,height, width))
    observed = np.zeros((layers,height, width), dtype=bool)
    for layer,start, ends, hits, scan_matched in scans:
        start_cell = np.floor((start - origin) / resolution).astype(int)
        end_cells = np.floor((ends - origin) / resolution).astype(int)
        # Rays ending in the same cell with the same hit state trace exactly
        # the same integer cells. Deduplicate before Python ray traversal.
        # A flat cell index plus one hit bit avoids sorting three-column rows.
        records = np.unique(2 * (end_cells[:, 1] * width + end_cells[:, 0]) + hits)
        free, occupied = set(), set()
        for record in records.tolist():
            end_y, end_x = divmod(record // 2, int(width))
            hit = record % 2
            cells = list(ray_cells(start_cell, (end_x, end_y)))
            free.update(cells[:-1] if hit else cells)
            if hit and scan_matched:
                occupied.add(cells[-1])
        # Each scan contributes once per cell; hit endpoints win over crossing rays.
        # Explicit dead-reckoning fallback clears only measured ray interiors,
        # at reduced evidence weight. It never adds unverified occupied hits.
        weight = 1.0 if scan_matched else .35
        for cells, evidence in ((free - occupied, -0.7*weight), (occupied, 0.9)):
            if cells:
                xs, ys = np.array(list(cells)).T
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
