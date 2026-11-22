"""Temperature maps from the samples of the compact layout runs.

Reads the results.json written by scripts/run_inspection_experiments.py,
builds a map from each run's samples (and the readings taken while driving,
if the run kept them) and scores it against the field those runs use. Next to it, the inspection rule's own result on the same samples
(a confirmed point within 0.35 m of a hot region), so the two can be compared.
Hot regions here are of the whole field; integration/metrics.py only counts
the part a robot can reach, so its recall can differ a little (layout 2 has a
partition inside the first hotspot).

    python3 tools/temperature_from_runs.py logs/experiments_static/results.json [--plots DIR]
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
sys.path.insert(0, os.path.join(ROOT, "tools"))
from sampling_spacing import COMPACT, CONFIRM_TOLERANCE, MAP_TOLERANCE  # noqa: E402
from temperature_mapping.evaluate import evaluate_map, true_hot_regions  # noqa: E402
from temperature_mapping.heat_map import build_heat_map, min_distance  # noqa: E402

BOUNDS = (-3.0, 3.0, -2.5, 2.5)
SPAWN = (0.0, -1.5, math.pi / 2)   # map frame origin in the world, as in the runner


def to_world(points, origin=SPAWN):
    """Map frame (robot start) to world, same as integration/metrics.py."""
    p = np.asarray(points, float).reshape(-1, 2)
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return p @ np.array([[c, s], [-s, c]]) + np.asarray(origin[:2])


def runs(results):
    for pair in results["pairs"]:
        for policy in pair.get("policies", []):
            if policy.get("samples"):
                yield pair, policy


def score(policy, plot_dir=None, name=""):
    world = to_world([s["position_m"] for s in policy["samples"]])
    samples = [dict(s, position_m=p.tolist()) for s, p in zip(policy["samples"], world)]
    # readings taken while driving, if the run kept them, go into the map too;
    # the inspection rule still only counts the stops
    en_route = policy.get("en_route_readings") or []
    moving = [dict(r, position_m=p.tolist()) for r, p in
              zip(en_route, to_world([r["position_m"] for r in en_route]))] if en_route else []
    hm = build_heat_map(samples + moving, BOUNDS, 0.1, COMPACT["sensor_noise_c"])
    m = evaluate_map(hm, COMPACT, tolerance=MAP_TOLERANCE)
    regions = true_hot_regions(COMPACT, hm.xs, hm.ys)
    confirmed = np.array([p for s, p in zip(samples, world) if s["confirmed_above_threshold"]]).reshape(-1, 2)
    rule_found = sum(min_distance(r["cells_xy"], confirmed) <= CONFIRM_TOLERANCE for r in regions)
    if plot_dir:
        plot(hm, world, confirmed, os.path.join(plot_dir, name + ".png"))
    return {"samples": len(samples), "en_route": len(moving), "regions": len(regions), "rule_found": rule_found,
            "map_found": m["matched"], "map_false_pos": m["false_positives"],
            "peak_err_max_m": max(m["peak_errors_m"], default=None),
            "rmse_near_hotspots_c": m["rmse_near_hotspots_c"], "hot_area_iou": m["hot_area_iou"]}


def plot(hm, world, confirmed, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from temperature_mapping.evaluate import true_temperature

    gx, gy = np.meshgrid(hm.xs, hm.ys)
    truth = true_temperature(COMPACT, gx, gy)
    extent = (BOUNDS[0], BOUNDS[1], BOUNDS[2], BOUNDS[3])
    lo, hi = COMPACT["base_temperature_c"], COMPACT["base_temperature_c"] + 9
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), constrained_layout=True)
    hot = (truth >= COMPACT["threshold_c"], hm.hot_cells(COMPACT["threshold_c"]))
    for ax, grid, edge, title in ((axes[0], truth, hot[0], "True field"), (axes[1], hm.mean, hot[1], "Map from samples")):
        im = ax.imshow(grid, origin="lower", extent=extent, vmin=lo, vmax=hi, cmap="inferno")
        if edge.any():
            ax.contour(gx, gy, edge.astype(float), levels=[0.5], colors="cyan", linewidths=1)
        ax.set_title(title)
        ax.set_xlabel("x (m)")
        ax.set_aspect("equal")
    axes[1].plot(world[:, 0], world[:, 1], ".", color="white", ms=4, label="sample")
    if len(confirmed):
        axes[1].plot(confirmed[:, 0], confirmed[:, 1], "o", mfc="none", mec="lime", ms=7, label="confirmed")
    axes[1].legend(loc="lower right", fontsize=8)
    axes[0].set_ylabel("y (m)")
    fig.colorbar(im, ax=axes, label="temperature (C)", shrink=0.8)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results", nargs="+")
    ap.add_argument("--plots", default=None, help="folder for one true/map figure per run")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "temperature", "runs.csv"))
    args = ap.parse_args()
    if args.plots:
        os.makedirs(args.plots, exist_ok=True)

    rows = []
    print("spacing  sampling            layout  seed  strategy  samples  rule found  map found  map false pos  "
          "peak err max m  rmse near C  hot IoU")
    for path in args.results:
        results = json.load(open(path))
        # older results have no snap or refine settings: plain grid
        sampling = ("snap" if results.get("snap_margin") else "grid") + (
            f"+refine{results['refine_rounds']}" if results.get("refine_rounds") else "") + (
            "+moving" if results.get("en_route_readings") else "")
        for pair, policy in runs(results):
            name = f"s{results['spacing_m']}_{sampling}_l{pair['layout']}_seed{pair['seed']}_{policy['strategy']}"
            r = score(policy, args.plots, name)
            row = {"source": os.path.basename(os.path.dirname(os.path.abspath(path))),
                   "spacing_m": results["spacing_m"], "sampling": sampling, "layout": pair["layout"],
                   "seed": pair["seed"], "strategy": policy["strategy"], "state": policy.get("state"),
                   "refinement_samples": sum(bool(s.get("refinement")) for s in policy["samples"]), **r}
            rows.append(row)
            pk = "-" if r["peak_err_max_m"] is None else f"{r['peak_err_max_m']:.2f}"
            print(f"{row['spacing_m']:7.2f}  {sampling:<18}  {row['layout']:6d}  {row['seed']:4d}  {row['strategy']:<8}  "
                  f"{r['samples']:7d}  {r['rule_found']:4d} / {r['regions']}  {r['map_found']:5d} / {r['regions']}  "
                  f"{r['map_false_pos']:13d}  {pk:>14}  {r['rmse_near_hotspots_c']:11.2f}  {r['hot_area_iou']:7.2f}")
    if not rows:
        print("no runs with samples")
        return 1

    for spacing, sampling in sorted({(r["spacing_m"], r["sampling"]) for r in rows}):
        sel = [r for r in rows if (r["spacing_m"], r["sampling"]) == (spacing, sampling)]
        regions = sum(r["regions"] for r in sel)
        print(f"spacing {spacing} {sampling}: rule {sum(r['rule_found'] for r in sel) / regions:.3f}, "
              f"map {sum(r['map_found'] for r in sel) / regions:.3f} of {regions} hot regions in {len(sel)} runs")
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {os.path.relpath(args.out, ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
