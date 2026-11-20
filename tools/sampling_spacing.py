"""Hotspot recall against sampling grid spacing, offline.

For each spacing: a square grid at a random offset, 3 noisy readings per
point, then which hotspots are found by
  - the inspection rule: all readings >= threshold and the point within
    0.35 m of the hot region
  - the temperature map: a hot region with its peak within 0.5 m of it
No walls or shelves here, so it's the best case for each spacing.

    python3 tools/sampling_spacing.py [--field factory|compact] [--trials N]
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
from temperature_mapping.evaluate import evaluate_map, hot_radius, true_hot_regions, true_temperature  # noqa: E402
from temperature_mapping.heat_map import build_heat_map  # noqa: E402

SPACINGS = (0.5, 0.6, 0.75, 0.9, 1.0, 1.1, 1.2, 1.37, 1.5)
READINGS = 3            # per point, as in the inspection mission
CONFIRM_TOLERANCE = 0.35
MAP_TOLERANCE = 0.5

# field of the compact layout runs (scripts/run_inspection_experiments.py on
# Letian's integration branch), in a 6 x 5 m room
COMPACT = {"base_temperature_c": 20, "threshold_c": 25, "sensor_noise_c": 0.1,
           "hotspots": [{"x_m": 1.6, "y_m": 1.5, "peak_rise_c": 9, "radius_m": 0.65},
                        {"x_m": -1.7, "y_m": 0.6, "peak_rise_c": 8, "radius_m": 0.55}]}


def windows(name):
    """Field and the map bounds to use for it."""
    if name == "compact":
        return COMPACT, [(-3.0, 3.0, -2.5, 2.5)]
    field = json.load(open(os.path.join(ROOT, "config", "temperature_field.json")))
    # hotspots are far apart in the factory, so map a 10 m square around each
    return field, [(h["x_m"] - 5, h["x_m"] + 5, h["y_m"] - 5, h["y_m"] + 5) for h in field["hotspots"]]


def grid_points(bounds, spacing, offset):
    x0, x1, y0, y1 = bounds
    xs = np.arange(x0 + offset[0], x1, spacing)
    ys = np.arange(y0 + offset[1], y1, spacing)
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel()])


def gap(cells, points):
    """Smallest distance between two point sets, inf if either is empty."""
    if len(cells) == 0 or len(points) == 0:
        return math.inf
    return float(np.min(np.hypot(cells[:, None, 0] - points[None, :, 0], cells[:, None, 1] - points[None, :, 1])))


def run_window(field, bounds, spacing, rng):
    pts = grid_points(bounds, spacing, rng.uniform(0, spacing, 2))
    sd = field["sensor_noise_c"]
    truth = true_temperature(field, pts[:, 0], pts[:, 1])
    readings = truth[:, None] + rng.normal(0, sd, (len(pts), READINGS))
    samples = [{"position_m": p.tolist(), "readings_c": r.tolist()} for p, r in zip(pts, readings)]

    hm = build_heat_map(samples, bounds, 0.1, sd)
    regions = true_hot_regions(field, hm.xs, hm.ys)
    confirmed = pts[(readings >= field["threshold_c"]).all(1)]
    confirm_found = sum(gap(reg["cells_xy"], confirmed) <= CONFIRM_TOLERANCE for reg in regions)
    m = evaluate_map(hm, field, tolerance=MAP_TOLERANCE)
    return {"points": len(pts), "regions": len(regions), "confirm_found": confirm_found,
            "map_found": m["matched"], "map_false_pos": m["false_positives"],
            "peak_errors": m["peak_errors_m"], "rmse_near": m["rmse_near_hotspots_c"], "iou": m["hot_area_iou"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", choices=("factory", "compact"), default="factory")
    ap.add_argument("--trials", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=None, help="csv path, default results/temperature/spacing_<field>.csv")
    args = ap.parse_args()
    field, bounds = windows(args.field)
    rng = np.random.default_rng(args.seed)

    radii = [hot_radius(field, h) for h in field["hotspots"]]
    print(f"{args.field} field, noise {field['sensor_noise_c']} C, {READINGS} readings per point, {args.trials} trials")
    print("hot radius per hotspot: " + ", ".join(f"{r:.3f} m" for r in radii)
          + f"; full coverage needs spacing <= {math.sqrt(2) * min(radii):.2f} m")
    print("spacing  points  confirm recall  map recall  map false pos  peak err med/max m  "
          "rmse near C  hot IoU")
    rows = []
    for spacing in SPACINGS:
        res = [run_window(field, b, spacing, rng) for _ in range(args.trials) for b in bounds]
        regions = sum(r["regions"] for r in res)
        peaks = sorted(e for r in res for e in r["peak_errors"])
        row = {"spacing_m": spacing,
               "points_per_window": float(np.mean([r["points"] for r in res])),
               "confirm_recall": sum(r["confirm_found"] for r in res) / regions,
               "map_recall": sum(r["map_found"] for r in res) / regions,
               "map_false_pos_per_window": float(np.mean([r["map_false_pos"] for r in res])),
               "peak_err_median_m": float(np.median(peaks)) if peaks else None,
               "peak_err_max_m": peaks[-1] if peaks else None,
               "rmse_near_hotspots_c": float(np.mean([r["rmse_near"] for r in res])),
               "hot_area_iou": float(np.mean([r["iou"] for r in res if r["iou"] is not None]))}
        rows.append(row)
        pk = (f"{row['peak_err_median_m']:.2f} / {row['peak_err_max_m']:.2f}" if peaks else "   -   ")
        print(f"{spacing:7.2f}  {row['points_per_window']:6.0f}  {row['confirm_recall']:14.3f}  "
              f"{row['map_recall']:10.3f}  {row['map_false_pos_per_window']:13.2f}  {pk:>18}  "
              f"{row['rmse_near_hotspots_c']:11.2f}  {row['hot_area_iou']:7.2f}")

    out = args.out or os.path.join(ROOT, "results", "temperature", f"spacing_{args.field}.csv")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {os.path.relpath(out, ROOT)}")


if __name__ == "__main__":
    main()
