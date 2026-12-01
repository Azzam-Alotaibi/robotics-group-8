from dataclasses import dataclass

import numpy as np

from .geometry import compose, transform, wrap_angle, rotation


@dataclass
class Match:
    pose: np.ndarray
    accepted: bool
    rmse: float
    overlap: float
    reason: str
    information: np.ndarray | None = None


def nearest_points(source, target):
    indices, distances = [], []
    for start in range(0, len(source), 128):
        delta = source[start:start + 128, None, :] - target[None, :, :]
        squared = np.sum(delta * delta, axis=2)
        index = np.argmin(squared, axis=1)
        indices.extend(index)
        distances.extend(np.sqrt(squared[np.arange(len(index)), index]))
    return np.asarray(indices, dtype=int), np.asarray(distances)


def surface_normals(points):
    normals = np.zeros_like(points)
    valid = np.zeros(len(points), dtype=bool)
    for i, point in enumerate(points):
        squared = np.sum((points - point) ** 2, axis=1)
        neighbours = points[np.argsort(squared)[:7]]
        neighbours = neighbours[np.linalg.norm(neighbours - point, axis=1) < 0.3]
        if len(neighbours) < 3:
            continue
        values, vectors = np.linalg.eigh(np.cov(neighbours.T))
        # The direction with least variance is perpendicular to the local wall.
        if values[1] > 1e-5 and values[0] / values[1] < 0.08:
            normals[i] = vectors[:, 0]
            valid[i] = True
    return normals, valid


def icp(source, target, initial=(0, 0, 0), max_distance=0.35,
        min_overlap=0.55, max_rmse=0.04, iterations=35, allow_degenerate=False,
        min_singular_ratio=.01):
    """Estimate the source-to-target pose using point-to-line ICP, in metres/radians."""
    source, target = np.asarray(source), np.asarray(target)
    pose = np.array(initial, dtype=float)
    if not np.isfinite(min_singular_ratio) or not 0<min_singular_ratio<1:
        raise ValueError('Observability ratio must be between zero and one')
    partial = False
    if min(len(source), len(target)) < 20:
        return Match(pose, False, float('inf'), 0.0, 'too_few_points')
    normals, normal_valid = surface_normals(target)
    for _ in range(iterations):
        moved = transform(source, pose)
        indices, distances = nearest_points(moved, target)
        n = normals[indices]
        residual = np.sum(n * (moved - target[indices]), axis=1)
        valid = (distances < max_distance) & normal_valid[indices]
        if valid.sum() < 20:
            return Match(pose, False, float('inf'), float(valid.mean()), 'low_overlap')
        cutoff = max(0.015, float(np.quantile(np.abs(residual[valid]), 0.85)))
        keep = valid & (np.abs(residual) <= cutoff)
        p, n = moved[keep], n[keep]
        # n dot (R(delta_yaw) p + delta_xy - q) linearises to J delta = -error.
        jacobian = np.column_stack((n, -n[:, 0] * p[:, 1] + n[:, 1] * p[:, 0]))
        step, _, rank, singular = np.linalg.lstsq(jacobian, -residual[keep],
                                                 rcond=min_singular_ratio if allow_degenerate else None)
        if rank < 3 or singular[-1] / singular[0] < min_singular_ratio:
            if not allow_degenerate or rank<2:
                return Match(pose, False, float('inf'), float(valid.mean()), 'degenerate_geometry')
            # Truncated least squares leaves the unobservable direction at its
            # encoder prediction instead of inventing a corridor constraint.
            partial = True
        if np.linalg.norm(step[:2]) > max_distance or abs(step[2]) > 0.35:
            return Match(pose, False, float('inf'), float(valid.mean()), 'large_correction')
        corrected = compose(step, pose)
        if rank == 2:
            # A target-frame rotation also moves the robot origin. Parallel
            # walls cannot observe the part of that motion along the corridor.
            _, normal_strength, axes = np.linalg.svd(n, full_matrices=False)
            if normal_strength[1] < normal_strength[0] * min_singular_ratio:
                rotation_shift = corrected[:2] - pose[:2] - step[:2]
                corrected[:2] -= axes[1] * (axes[1] @ rotation_shift)
        pose = corrected
        if np.linalg.norm(step[:2]) < 1e-5 and abs(step[2]) < 1e-5:
            break
    moved = transform(source, pose)
    indices, distances = nearest_points(moved, target)
    valid = (distances < max_distance) & normal_valid[indices]
    overlap = float(valid.mean())
    residual = np.sum(normals[indices] * (moved - target[indices]), axis=1)
    rmse = float(np.sqrt(np.mean(residual[valid] ** 2))) if valid.any() else float('inf')
    reason = 'matched'
    if valid.sum() < 20 or overlap < min_overlap:
        reason = 'low_overlap'
    elif rmse > max_rmse:
        reason = 'high_error'
    elif (np.linalg.norm(pose[:2] - np.asarray(initial[:2])) > max_distance
          or abs(wrap_angle(pose[2] - initial[2])) > 0.35):
        reason = 'large_correction'
    information = None
    if reason == 'matched' and partial:
        body_normals = normals[indices][valid] @ rotation(pose[2])
        points = source[valid]
        jac = np.column_stack((body_normals,
                               -body_normals[:,0]*points[:,1]+body_normals[:,1]*points[:,0]))
        # This PSD scan information has zero information along the corridor.
        # The independent odometry edge supplies that direction and covariance.
        _,singular,vh = np.linalg.svd(jac,full_matrices=False)
        values = np.where(singular >= singular[0]*min_singular_ratio,singular**2,0)
        information = (vh.T*values) @ vh / max(1,len(jac)) / max(.01,rmse)**2
        reason = 'matched_partial'
    return Match(pose, reason in ('matched','matched_partial'), rmse, overlap, reason, information)
