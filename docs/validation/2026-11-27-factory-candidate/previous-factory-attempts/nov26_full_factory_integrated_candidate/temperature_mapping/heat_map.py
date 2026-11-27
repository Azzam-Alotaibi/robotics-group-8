"""Temperature map from the inspection samples, using a Gaussian process.

The prior mean is the median sample, which is about ambient when most samples
are away from hotspots. Length scale and signal sd come from the marginal
likelihood of the samples near warm ones, since samples at ambient don't say
anything about the shape of a hotspot.

Hotspots are only reported inside the area the samples cover: within the
convex hull of the samples and within one length scale of one. Outside it the
mean is extrapolation, and with few samples it can run a peak into a wall or
a corner nobody measured.
"""
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

LENGTH_SCALES = (0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0)   # m
SIGNAL_SDS = (1.0, 2.0, 4.0, 8.0, 16.0)                          # deg C
NEIGHBOURHOOD = 3.0   # m, samples this close to a warm one are used for fitting
BATCH = 4000          # map cells per kernel block
MAX_SD_SAMPLES = 2000


@dataclass
class HeatMap:
    xs: np.ndarray        # cell centre x, shape (w,)
    ys: np.ndarray        # cell centre y, shape (h,)
    mean: np.ndarray      # deg C, shape (h, w)
    sd: Optional[np.ndarray]    # deg C, None if skipped or nothing was warm
    resolution: float
    ambient: float
    length_scale: Optional[float]
    signal_sd: Optional[float]
    support: Optional[np.ndarray] = None   # cells the samples cover, see above

    def hot_cells(self, threshold, mask=None):
        """Cells at or above threshold that have a sample close enough to back them."""
        hot = self.mean >= threshold
        if self.support is not None:
            hot &= self.support
        if mask is not None:
            hot &= mask
        return hot

    def hotspots(self, threshold, mask=None, min_cells=1):
        """Connected regions at or above threshold, hottest first."""
        hot = self.hot_cells(threshold, mask)
        out = []
        for cells in connected_regions(hot):
            if len(cells) < min_cells:
                continue
            r, c = np.array(cells).T
            t = self.mean[r, c]
            k = int(np.argmax(t))
            w = t - threshold + 1e-9
            out.append({"peak_xy": (float(self.xs[c[k]]), float(self.ys[r[k]])),
                        "peak_c": float(t[k]),
                        "centre_xy": (float(np.sum(w * self.xs[c]) / w.sum()),
                                      float(np.sum(w * self.ys[r]) / w.sum())),
                        "area_m2": len(cells) * self.resolution ** 2})
        return sorted(out, key=lambda h: -h["peak_c"])


def sample_arrays(samples, noise_sd):
    """Positions, mean temperatures and noise variances.

    Takes inspection records or (x, y, temperature) tuples (one reading each).
    """
    xy, t, var = [], [], []
    for s in samples:
        if isinstance(s, dict):
            readings = s.get("readings_c") or [s["mean_c"]]
            xy.append(s["position_m"][:2])
            t.append(float(np.mean(readings)))
            var.append(noise_sd ** 2 / len(readings))
        else:
            xy.append(s[:2])
            t.append(float(s[2]))
            var.append(noise_sd ** 2)
    return np.asarray(xy, float).reshape(-1, 2), np.asarray(t, float), np.asarray(var, float)


def _kernel(a, b, length, signal_sd):
    d2 = ((a[:, None, :] - b[None, :, :]) ** 2).sum(-1)
    return signal_sd ** 2 * np.exp(-d2 / (2 * length ** 2))


def _log_likelihood(xy, y, var, length, signal_sd):
    k = _kernel(xy, xy, length, signal_sd) + np.diag(var)
    try:
        chol = np.linalg.cholesky(k)
    except np.linalg.LinAlgError:
        return -math.inf
    alpha = np.linalg.solve(chol.T, np.linalg.solve(chol, y))
    return float(-0.5 * y @ alpha - np.log(np.diag(chol)).sum() - 0.5 * len(y) * math.log(2 * math.pi))


def _clusters(xy, idx, reach):
    """Split sample indices into groups linked by distance <= reach."""
    left, groups = set(idx), []
    while left:
        stack, group = [left.pop()], []
        while stack:
            i = stack.pop()
            group.append(i)
            near = [j for j in left if math.dist(xy[i], xy[j]) <= reach]
            for j in near:
                left.remove(j)
            stack += near
        groups.append(sorted(group))
    return groups


def fit_hyperparameters(xy, y, var, ambient, noise_sd):
    """Best (length scale, signal sd) on the samples around warm ones, or None."""
    warm = np.flatnonzero(y - ambient > 3 * noise_sd)
    if len(warm) == 0:
        return None
    near = set()
    for i in warm:
        dist = np.hypot(xy[:, 0] - xy[i, 0], xy[:, 1] - xy[i, 1])
        near.update(np.flatnonzero(dist <= NEIGHBOURHOOD).tolist())
    groups = _clusters(xy, near, NEIGHBOURHOOD)
    best = None
    for length in LENGTH_SCALES:
        for signal_sd in SIGNAL_SDS:
            ll = sum(_log_likelihood(xy[g], y[g] - ambient, var[g], length, signal_sd) for g in groups)
            if best is None or ll > best[0]:
                best = (ll, length, signal_sd)
    return best[1], best[2]


def build_heat_map(samples, bounds, resolution=0.1, noise_sd=0.2, length_scale=None, signal_sd=None,
                   ambient=None, with_sd=True):
    """Map over (x0, x1, y0, y1). noise_sd is per reading; length scale and
    signal sd are fitted unless both are given. ambient defaults to the median
    sample; pass it when the samples are a warm subset. with_sd=False skips
    the sd, which is most of the work on a big map."""
    xy, t, var = sample_arrays(samples, noise_sd)
    if len(t) == 0:
        raise ValueError("no samples")
    x0, x1, y0, y1 = bounds
    xs = np.arange(x0 + resolution / 2, x1, resolution)
    ys = np.arange(y0 + resolution / 2, y1, resolution)
    ambient = float(np.median(t)) if ambient is None else float(ambient)
    if length_scale is None or signal_sd is None:
        fitted = fit_hyperparameters(xy, t, var, ambient, noise_sd)
        if fitted is None:
            # nothing warm, so nothing to fit: flat at ambient
            flat = np.full((len(ys), len(xs)), ambient)
            return HeatMap(xs, ys, flat, None, resolution, ambient, None, None)
        length_scale, signal_sd = fitted
    k = _kernel(xy, xy, length_scale, signal_sd) + np.diag(var)
    alpha = np.linalg.solve(k, t - ambient)
    # sd costs n^2 per cell, skip it when there are lots of samples
    k_inv = np.linalg.inv(k) if with_sd and len(t) <= MAX_SD_SAMPLES else None
    gx, gy = np.meshgrid(xs, ys)
    cells = np.column_stack([gx.ravel(), gy.ravel()])
    mean = np.empty(len(cells))
    sd = np.empty(len(cells)) if k_inv is not None else None
    support = np.empty(len(cells), bool)
    for i in range(0, len(cells), BATCH):
        ks = _kernel(cells[i:i + BATCH], xy, length_scale, signal_sd)
        mean[i:i + BATCH] = ambient + ks @ alpha
        # the kernel drops to exp(-1/2) of its peak at one length scale
        support[i:i + BATCH] = ks.max(1) >= signal_sd ** 2 * math.exp(-0.5)
        if sd is not None:
            v = signal_sd ** 2 - ((ks @ k_inv) * ks).sum(1)
            sd[i:i + BATCH] = np.sqrt(np.maximum(v, 0))
    support &= inside_hull(cells, xy, tol=resolution)
    shape = (len(ys), len(xs))
    return HeatMap(xs, ys, mean.reshape(shape), None if sd is None else sd.reshape(shape),
                   resolution, ambient, float(length_scale), float(signal_sd), support.reshape(shape))


def inside_hull(points, xy, tol=0.0):
    """Which points are in the convex hull of xy, give or take tol.
    With fewer than 3 distinct samples there is no area, so all pass."""
    hull = _convex_hull(xy)
    if len(hull) < 3:
        return np.ones(len(points), bool)
    inside = np.ones(len(points), bool)
    for a, b in zip(hull, np.roll(hull, -1, axis=0)):
        edge = b - a
        # hull is anticlockwise, so inside is to the left of every edge
        cross = edge[0] * (points[:, 1] - a[1]) - edge[1] * (points[:, 0] - a[0])
        inside &= cross >= -tol * np.hypot(*edge)
    return inside


def _convex_hull(xy):
    """Anticlockwise hull vertices (monotone chain)."""
    pts = sorted(set(map(tuple, np.round(xy, 9))))
    if len(pts) < 3:
        return np.array(pts)

    def turn(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and turn(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and turn(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def min_distance(a, b):
    """Smallest distance between two sets of xy points, inf if either is empty."""
    a = np.asarray(a, float).reshape(-1, 2)
    b = np.asarray(b, float).reshape(-1, 2)
    if len(a) == 0 or len(b) == 0:
        return math.inf
    return float(np.min(np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])))


def connected_regions(mask):
    """4-connected regions of a boolean grid, as lists of (row, col)."""
    todo = set(zip(*np.nonzero(mask)))
    out = []
    while todo:
        stack = [todo.pop()]
        region = []
        while stack:
            r, c = stack.pop()
            region.append((r, c))
            for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if n in todo:
                    todo.remove(n)
                    stack.append(n)
        out.append(region)
    return out
