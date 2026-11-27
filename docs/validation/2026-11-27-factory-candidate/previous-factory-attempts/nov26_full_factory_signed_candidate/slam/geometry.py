import numpy as np


def wrap_angle(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def rotation(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def transform(points, pose):
    """Rotate body-frame points into the parent frame, then translate them."""
    return np.asarray(points) @ rotation(pose[2]).T + pose[:2]


def compose(first, second):
    xy = transform(np.asarray(second[:2]), first)
    return np.array([*xy, wrap_angle(first[2] + second[2])])


def between(first, second):
    """Express the second pose in the first pose's coordinate frame."""
    xy = rotation(first[2]).T @ (np.asarray(second[:2]) - first[:2])
    return np.array([*xy, wrap_angle(second[2] - first[2])])


def scan_to_points(ranges, angles):
    return np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))


def downsample(points, cell_size=0.04):
    if len(points) == 0:
        return np.empty((0, 2))
    cells = np.floor(points / cell_size).astype(np.int64)
    _, indices = np.unique(cells, axis=0, return_index=True)
    return points[np.sort(indices)]
