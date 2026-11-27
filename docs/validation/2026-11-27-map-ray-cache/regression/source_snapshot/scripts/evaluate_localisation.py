"""Reproducible synthetic component evaluation; not Webots/factory evidence."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from localisation import GridMarkov, relative_motion, wrap_angle
from localisation.demo import make_map, synthetic_scan, trajectory


def run(seed):
    rng = np.random.default_rng(seed)
    grid = make_map()
    f = GridMarkov(grid, sensor_sigma_m=.18, max_beams=32)
    poses = list(trajectory())
    odom = np.array(poses[0], dtype=float)
    f.initialise(odom, .3, .2)
    angles = np.linspace(-2.0, 2.0, 100)
    rows = []
    previous = poses[0]
    started = time.perf_counter()
    for i, truth in enumerate(poses):
        if i:
            dx, dy, da = relative_motion(previous, truth)
            # Deliberately imperfect motion observations: 8% travel bias,
            # 5% turn bias, independent small zero-mean measurement noise.
            dx = dx * 1.08 + rng.normal(0, .005)
            dy += rng.normal(0, .003)
            da = da * 1.05 + rng.normal(0, .003)
            c, s = math.cos(odom[2]), math.sin(odom[2])
            odom += (c * dx - s * dy, s * dx + c * dy, da)
            odom[2] = wrap_angle(odom[2])
            f.predict(dx, dy, da)
        ranges = synthetic_scan(truth, angles) + rng.normal(0, .025, len(angles))
        f.correct(ranges, angles, .06, 8.0)
        e = f.estimate()
        rows.append({"seed": seed, "step": i, "truth_x_m": truth[0], "truth_y_m": truth[1],
                     "odom_x_m": odom[0], "odom_y_m": odom[1],
                     "estimate_x_m": e["x_m"], "estimate_y_m": e["y_m"],
                     "odometry_error_m": math.hypot(odom[0] - truth[0], odom[1] - truth[1]),
                     "localisation_error_m": math.hypot(e["x_m"] - truth[0], e["y_m"] - truth[1]),
                     "heading_error_rad": float(wrap_angle(e["theta_rad"] - truth[2]))})
        previous = truth
    def rmse(key):
        return float(np.sqrt(np.mean([row[key] ** 2 for row in rows])))
    return rows, {"seed": seed, "samples": len(rows),
                  "odometry_position_rmse_m": rmse("odometry_error_m"),
                  "localisation_position_rmse_m": rmse("localisation_error_m"),
                  "heading_rmse_rad": rmse("heading_error_rad"),
                  "elapsed_wall_s": time.perf_counter() - started}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("logs/localisation_synthetic"))
    parser.add_argument("--seeds", type=int, default=5)
    args = parser.parse_args()
    if args.seeds < 1:
        parser.error("--seeds must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    all_rows, results = [], []
    for seed in range(args.seeds):
        rows, result = run(seed)
        all_rows.extend(rows)
        results.append(result)
    with (args.output / "trajectories.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(all_rows[0]))
        writer.writeheader()
        writer.writerows(all_rows)
    summary = {"test_type": "synthetic_known_map_not_factory", "runs": results,
               "grid_resolution_m": .2, "heading_bins": 36,
               "motion_distance_scale": 1.08, "motion_turn_scale": 1.05,
               "lidar_noise_std_m": .025}
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
