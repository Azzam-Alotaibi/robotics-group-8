"""Sampling in the compact layouts, walls included, offline.

Picks sampling points the way integration/inspection.py does: cells of a
0.2 m map whose indices are multiples of the stride (spacing rounded up to
whole cells), that are clear of the walls by the 0.32 m robot radius and
reachable from the start. The map origin is random. Then compares

  grid    those points as they are
  snap    plus, for each grid point that fell on open floor inside the wall
          margin, the nearest reachable cell within half a stride, preferring
          one off the very edge of the margin and not within 0.8 m of a post
  refine  snap, then up to 3 rounds of extra points from the temperature map
          where a hotspot may be but nothing is confirmed yet

Hot regions and the 0.35 m match follow integration/metrics.py: only the part
of a region a robot centre can reach counts. Walls, partitions and shelf are
copied from scripts/run_inspection_experiments.py.

    python3 tools/sampling_layouts.py [--trials N]
"""
import argparse
import csv
import math
import os
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt, label

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from sampling_spacing import COMPACT, CONFIRM_TOLERANCE, MAP_TOLERANCE, READINGS  # noqa: E402
from temperature_mapping.evaluate import evaluate_map, true_temperature  # noqa: E402
from temperature_mapping.heat_map import build_heat_map, connected_regions, min_distance  # noqa: E402
from temperature_mapping.refine import refinement_points  # noqa: E402

CELL = 0.2           # learned map resolution
RADIUS = 0.32        # robot radius used for inflation
SPAWN = (0.0, -1.5)
BOUNDS = (-3.0, 3.0, -2.5, 2.5)
SPACINGS = (0.6, 0.8, 1.0, 1.2)
REFINE_ROUNDS = 3


def walls(layout):
    """Boxes (x0, x1, y0, y1) the lidar sees, and the shelf footprint."""
    boxes = [(-3.1, -2.9, -2.6, 2.6), (2.9, 3.1, -2.6, 2.6), (-3.1, 3.1, -2.6, -2.4), (-3.1, 3.1, 2.4, 2.6),
             (-3, -.7, -.7, -.5), (.7, 3, -.7, -.5)]
    if layout >= 1:
        boxes.append((-.1, .1, .7, 2.4))
    if layout == 2:
        boxes.append((1.3, 2.7, .8, 1.0))
    boxes += [(x - .03, x + .03, y - .03, y + .03) for x in (-2.65, -1.55) for y in (1.475, 1.925)]
    return boxes, (-2.65, -1.55, 1.475, 1.925)


def box_distance(x, y, boxes):
    """Distance from points to the nearest box (0 inside one)."""
    d = np.full(np.shape(x), np.inf)
    for x0, x1, y0, y1 in boxes:
        dx = np.maximum(np.maximum(x0 - x, x - x1), 0)
        dy = np.maximum(np.maximum(y0 - y, y - y1), 0)
        d = np.minimum(d, np.hypot(dx, dy))
    return d


def flood(free, start, diagonal):
    """Cells of a boolean grid connected to start."""
    if not free[start]:
        return np.zeros_like(free)
    seen = np.zeros_like(free)
    seen[start] = True
    stack = [start]
    steps = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    if diagonal:
        steps += [(1, 1), (1, -1), (-1, 1), (-1, -1)]
    h, w = free.shape
    while stack:
        r, c = stack.pop()
        for dr, dc in steps:
            n = (r + dr, c + dc)
            if not (0 <= n[0] < h and 0 <= n[1] < w) or seen[n] or not free[n]:
                continue
            if dr and dc and not (free[r + dr, c] and free[r, c + dc]):
                continue
            seen[n] = True
            stack.append(n)
    return seen


class RobotMap:
    """The robot's 0.2 m map of a layout with a random origin."""

    def __init__(self, layout, rng):
        boxes, _ = walls(layout)
        self.origin = np.array([BOUNDS[0] - 0.3, BOUNDS[2] - 0.3]) - rng.uniform(0, CELL, 2)
        n = np.ceil((np.array([BOUNDS[1], BOUNDS[3]]) + 0.3 - self.origin) / CELL).astype(int)
        cx = self.origin[0] + (np.arange(n[0]) + 0.5) * CELL
        cy = self.origin[1] + (np.arange(n[1]) + 0.5) * CELL
        gx, gy = np.meshgrid(cx, cy)
        # a cell is occupied if a box overlaps it; inflated like inspection.py,
        # radius plus half a cell diagonal
        occupied = box_distance(gx, gy, [(a - CELL / 2, b + CELL / 2, c - CELL / 2, d + CELL / 2)
                                         for a, b, c, d in boxes]) == 0
        occ = np.column_stack([gx[occupied], gy[occupied]])
        limit = RADIUS + CELL * math.sqrt(2) / 2
        clear = np.ones_like(occupied)
        for x, y in occ:
            clear &= np.hypot(gx - x, gy - y) > limit
        self.cx, self.cy = cx, cy
        self.reachable = flood(clear, self.cell(SPAWN), diagonal=True)
        # open floor the robot has mapped, margin or not
        self.known_free = flood(~occupied, self.cell(SPAWN), diagonal=False)
        # snapping keeps 0.8 m away from posts, as inspection.py does
        blobs, _ = label(occupied, structure=np.ones((3, 3)))
        sizes = np.bincount(blobs.ravel())
        posts = (blobs > 0) & (sizes[blobs] <= 4)
        self.near_post = (distance_transform_edt(~posts) * CELL <= 0.8) if posts.any() else posts

    def cell(self, xy):
        c, r = np.floor((np.asarray(xy) - self.origin) / CELL).astype(int)
        return int(r), int(c)

    def can_reach_comfortably(self, x, y):
        r, c = self.cell((x, y))
        return self.comfortable(r, c)

    def can_reach(self, x, y):
        r, c = self.cell((x, y))
        return 0 <= r < self.reachable.shape[0] and 0 <= c < self.reachable.shape[1] and bool(self.reachable[r, c])

    def points(self, stride, phase, snap):
        h, w = self.reachable.shape
        lattice = [(r, c) for r in range(phase[1], h, stride) for c in range(phase[0], w, stride)]
        chosen = [p for p in lattice if self.reachable[p]]
        if snap:
            for r, c in lattice:
                if self.reachable[r, c] or not self.known_free[r, c]:
                    continue
                near = self._nearest_reachable(r, c, stride // 2)
                # skip it if a point already covers that spot
                if near is not None and all(math.dist(near, p) >= stride / 2 for p in chosen):
                    chosen.append(near)
        if not chosen:
            chosen = [self.cell(SPAWN)]   # inspection.py falls back to the start too
        return np.array([(self.cx[c], self.cy[r]) for r, c in chosen]).reshape(-1, 2)

    def comfortable(self, r, c):
        """Reachable with all eight neighbours reachable, as in inspection.py."""
        h, w = self.reachable.shape
        return all(0 <= r + dr < h and 0 <= c + dc < w and self.reachable[r + dr, c + dc]
                   for dr in (-1, 0, 1) for dc in (-1, 0, 1))

    def _nearest_reachable(self, r, c, reach):
        # off the edge of the margin if there is one, else the nearest reachable
        best = None
        h, w = self.reachable.shape
        for dr in range(-reach, reach + 1):
            for dc in range(-reach, reach + 1):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and self.reachable[rr, cc] and not self.near_post[rr, cc]:
                    key = (not self.comfortable(rr, cc), math.hypot(dr, dc))
                    if best is None or key < best[0]:
                        best = (key, (rr, cc))
        return None if best is None else best[1]


def accessible(layout, xs, ys):
    """Where a robot centre can be, as integration/metrics.py works it out."""
    boxes, shelf = walls(layout)
    gx, gy = np.meshgrid(xs, ys)
    clear = box_distance(gx, gy, boxes + [shelf]) > RADIUS
    start = (int((SPAWN[1] - ys[0]) / (ys[1] - ys[0]) + 0.5), int((SPAWN[0] - xs[0]) / (xs[1] - xs[0]) + 0.5))
    return flood(clear, start, diagonal=False)


def read(points, rng):
    t = true_temperature(COMPACT, points[:, 0], points[:, 1])
    return t[:, None] + rng.normal(0, COMPACT["sensor_noise_c"], (len(points), READINGS))


def score(points, readings, mask):
    samples = [{"position_m": p.tolist(), "readings_c": r.tolist()} for p, r in zip(points, readings)]
    hm = build_heat_map(samples, BOUNDS, 0.1, COMPACT["sensor_noise_c"])
    gx, gy = np.meshgrid(hm.xs, hm.ys)
    hot = (true_temperature(COMPACT, gx, gy) >= COMPACT["threshold_c"]) & mask
    regions = [np.array([(hm.xs[c], hm.ys[r]) for r, c in cells]) for cells in connected_regions(hot)]
    confirmed = points[(readings >= COMPACT["threshold_c"]).all(1)]
    rule = sum(min_distance(reg, confirmed) <= CONFIRM_TOLERANCE for reg in regions)
    m = evaluate_map(hm, COMPACT, mask=mask, tolerance=MAP_TOLERANCE)
    return hm, confirmed, {"regions": len(regions), "rule_found": rule, "map_found": m["matched"],
                           "map_false_pos": m["false_positives"], "peak_errors": m["peak_errors_m"]}


def stride_of(spacing):
    # spacing rounded up to whole cells, as in inspection.py
    return max(1, math.ceil(spacing / CELL - 1e-9))


def run(layout, spacing, rng):
    robot = RobotMap(layout, rng)
    xs = np.arange(BOUNDS[0] + 0.05, BOUNDS[1], 0.1)
    ys = np.arange(BOUNDS[2] + 0.05, BOUNDS[3], 0.1)
    mask = accessible(layout, xs, ys)
    stride = stride_of(spacing)
    phase = rng.integers(0, stride, 2)
    out = {}

    pts = robot.points(stride, phase, snap=False)
    _, _, out["grid"] = score(pts, read(pts, rng), mask)
    out["grid"]["points"] = len(pts)

    pts = robot.points(stride, phase, snap=True)
    readings = read(pts, rng)
    hm, confirmed, out["snap"] = score(pts, readings, mask)
    out["snap"]["points"] = len(pts)

    # refine carries on from the snap points and their readings
    for _ in range(REFINE_ROUNDS):
        # as inspection.py: off the edge of the margin if possible
        extra = (refinement_points(hm, pts, confirmed, COMPACT["threshold_c"], robot.can_reach_comfortably)
                 or refinement_points(hm, pts, confirmed, COMPACT["threshold_c"], robot.can_reach))
        if not extra:
            break
        extra = np.array(extra)
        pts = np.vstack([pts, extra])
        readings = np.vstack([readings, read(extra, rng)])
        hm, confirmed, _ = score(pts, readings, mask)
    _, _, out["refine"] = score(pts, readings, mask)
    out["refine"]["points"] = len(pts)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "temperature", "spacing_layouts.csv"))
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    print(f"compact layouts 0-2 with walls, {args.trials} trials each, noise {COMPACT['sensor_noise_c']} C")
    print("spacing  variant  points  rule recall  map recall  map false pos  peak err med/max m")
    rows = []
    for spacing in SPACINGS:
        res = [run(layout, spacing, rng) for layout in (0, 1, 2) for _ in range(args.trials)]
        for variant in ("grid", "snap", "refine"):
            sel = [r[variant] for r in res]
            regions = sum(s["regions"] for s in sel)
            peaks = sorted(e for s in sel for e in s["peak_errors"])
            row = {"spacing_m": spacing, "grid_m": round(stride_of(spacing) * CELL, 2), "variant": variant,
                   "points": float(np.mean([s["points"] for s in sel])),
                   "rule_recall": sum(s["rule_found"] for s in sel) / regions,
                   "map_recall": sum(s["map_found"] for s in sel) / regions,
                   "map_false_pos_per_run": float(np.mean([s["map_false_pos"] for s in sel])),
                   "peak_err_median_m": float(np.median(peaks)) if peaks else None,
                   "peak_err_max_m": peaks[-1] if peaks else None}
            rows.append(row)
            pk = f"{row['peak_err_median_m']:.2f} / {row['peak_err_max_m']:.2f}" if peaks else "-"
            print(f"{spacing:7.2f}  {variant:<7}  {row['points']:6.1f}  {row['rule_recall']:11.3f}  "
                  f"{row['map_recall']:10.3f}  {row['map_false_pos_per_run']:13.2f}  {pk:>18}")
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {os.path.relpath(args.out, ROOT)}")


if __name__ == "__main__":
    main()
