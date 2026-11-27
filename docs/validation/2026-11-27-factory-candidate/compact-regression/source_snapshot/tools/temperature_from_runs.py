"""Temperature maps from the samples of the compact layout runs.

Reads the results.json written by scripts/run_inspection_experiments.py,
builds a map from each run's samples (and the readings taken while driving,
if the run kept them) and scores it against the field those runs use. Next
to it, the inspection rule's own result on the same samples (a confirmed
point within 0.35 m of a hot region), so the two can be compared. Hot
regions here are of the whole field; integration/metrics.py only counts the
part a robot can reach, so its recall can differ a little (layout 2 has a
partition inside the first hotspot). That recall is kept as metrics_recall.

Runs that didn't finish are listed too, with what went wrong, so failures
stay in the counts. Given results for more than one sampling, the summary
also compares them on the runs that finished under all of them.

    python3 tools/temperature_from_runs.py logs/final_grid/results.json logs/final_all/results.json [--plots DIR]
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


STRATEGIES = ("uniform", "adaptive")


def sampling_name(results):
    # older results have no snap or refine settings: plain grid
    name = ("snap" if results.get("snap_margin") else "grid") + (
        f"+refine{results['refine_rounds']}" if results.get("refine_rounds") else "") + (
        "+moving" if results.get("en_route_readings") else "")
    radius = results.get("exploration_radius_m", 0.32)
    if radius != 0.32:
        name += f"+explore{radius:g}"
    return name + ("+randhot" if results.get("random_hotspots") else "")


def pair_field(pair):
    """The field of a run: the fixed compact one, or the hotspots the runner
    placed for that seed."""
    return dict(COMPACT, hotspots=pair["hotspots"]) if pair.get("hotspots") else COMPACT


def runs(results):
    """Every (pair, strategy) the runner planned, with its policy record or
    None when the mapping run failed and no policy was started."""
    for pair in results["pairs"]:
        policies = {p["strategy"]: p for p in pair.get("policies", [])}
        for strategy in STRATEGIES:
            yield pair, strategy, policies.get(strategy)


def failure(pair, policy):
    """Why a run has nothing to score, or None if it finished."""
    if policy is None:
        # exploration can finish and the map handoff still fail, so give both
        outcomes = pair.get("exploration_outcomes") or []
        reason = (f"exploration {outcomes[0].get('state')}, {outcomes[0].get('reason')}"
                  if outcomes else "no exploration log")
        return f"{pair.get('state')} ({reason})"
    if not policy.get("samples"):
        return policy.get("state") or "no samples"
    return None


def mission_fields(policy):
    m = policy.get("metrics") or {}
    return {"distance_m": policy.get("distance_estimated_m"),
            "elapsed_s": policy.get("elapsed_s"), "metrics_recall": m.get("hotspot_recall"),
            "collisions": m.get("collisions"), "return_error_m": m.get("true_return_error_m")}


def score(policy, field=COMPACT, plot_dir=None, name=""):
    world = to_world([s["position_m"] for s in policy["samples"]])
    samples = [dict(s, position_m=p.tolist()) for s, p in zip(policy["samples"], world)]
    # readings taken while driving, if the run kept them, go into the map too;
    # the inspection rule still only counts the stops
    en_route = policy.get("en_route_readings") or []
    moving = [dict(r, position_m=p.tolist()) for r, p in
              zip(en_route, to_world([r["position_m"] for r in en_route]))] if en_route else []
    hm = build_heat_map(samples + moving, BOUNDS, 0.1, field["sensor_noise_c"])
    m = evaluate_map(hm, field, tolerance=MAP_TOLERANCE)
    regions = true_hot_regions(field, hm.xs, hm.ys)
    confirmed = np.array([p for s, p in zip(samples, world) if s["confirmed_above_threshold"]]).reshape(-1, 2)
    rule_found = sum(min_distance(r["cells_xy"], confirmed) <= CONFIRM_TOLERANCE for r in regions)
    if plot_dir:
        plot(hm, world, confirmed, os.path.join(plot_dir, name + ".png"), field)
    return {"samples": len(samples), "en_route": len(moving), "regions": len(regions), "rule_found": rule_found,
            "map_found": m["matched"], "map_false_pos": m["false_positives"],
            "peak_err_max_m": max(m["peak_errors_m"], default=None),
            "rmse_near_hotspots_c": m["rmse_near_hotspots_c"], "hot_area_iou": m["hot_area_iou"]}


def plot(hm, world, confirmed, path, field=COMPACT):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from temperature_mapping.evaluate import true_temperature

    gx, gy = np.meshgrid(hm.xs, hm.ys)
    truth = true_temperature(field, gx, gy)
    extent = (BOUNDS[0], BOUNDS[1], BOUNDS[2], BOUNDS[3])
    lo, hi = field["base_temperature_c"], field["base_temperature_c"] + 9
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), constrained_layout=True)
    hot = (truth >= field["threshold_c"], hm.hot_cells(field["threshold_c"]))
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
    print("spacing  sampling            layout  seed  strategy  stops  rule found  map found  map false pos  "
          "peak err max m  rmse near C  hot IoU  collisions")
    for path in args.results:
        results = json.load(open(path))
        sampling = sampling_name(results)
        for pair, strategy, policy in runs(results):
            row = {"source": os.path.basename(os.path.dirname(os.path.abspath(path))),
                   "spacing_m": results["spacing_m"], "sampling": sampling, "layout": pair["layout"],
                   "seed": pair["seed"], "strategy": strategy,
                   "state": policy.get("state") if policy else pair.get("state"),
                   "failure": failure(pair, policy)}
            rows.append(row)
            if row["failure"]:
                print(f"{row['spacing_m']:7.2f}  {sampling:<18}  {row['layout']:6d}  {row['seed']:4d}  {strategy:<8}  "
                      f"not scored: {row['failure']}")
                continue
            name = f"s{results['spacing_m']}_{sampling}_l{pair['layout']}_seed{pair['seed']}_{strategy}"
            r = score(policy, pair_field(pair), args.plots, name)
            row.update(refinement_samples=sum(bool(s.get("refinement")) for s in policy["samples"]),
                       **mission_fields(policy), **r)
            pk = "-" if r["peak_err_max_m"] is None else f"{r['peak_err_max_m']:.2f}"
            col = "-" if row["collisions"] is None else row["collisions"]
            print(f"{row['spacing_m']:7.2f}  {sampling:<18}  {row['layout']:6d}  {row['seed']:4d}  {strategy:<8}  "
                  f"{r['samples']:5d}  {r['rule_found']:4d} / {r['regions']}  {r['map_found']:5d} / {r['regions']}  "
                  f"{r['map_false_pos']:13d}  {pk:>14}  {r['rmse_near_hotspots_c']:11.2f}  {r['hot_area_iou']:7.2f}  "
                  f"{col:>10}")
    if not rows:
        print("no runs found")
        return 1

    print()
    groups = sorted({(r["spacing_m"], r["sampling"]) for r in rows})
    for group in groups:
        summarise(f"spacing {group[0]} {group[1]}", [r for r in rows if (r["spacing_m"], r["sampling"]) == group])
    if len(groups) > 1:
        # only the runs every sampling finished, so a failure in one doesn't
        # count as a miss against it
        keys = [{(r["layout"], r["seed"], r["strategy"]) for r in rows
                 if (r["spacing_m"], r["sampling"]) == g and not r["failure"]} for g in groups]
        common = set.intersection(*keys)
        print(f"\non the {len(common)} runs that finished under every sampling:")
        for group in groups:
            summarise(f"spacing {group[0]} {group[1]}", [r for r in rows if (r["spacing_m"], r["sampling"]) == group
                                                         and (r["layout"], r["seed"], r["strategy"]) in common])

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {os.path.relpath(args.out, ROOT)}")
    return 0


def summarise(label, rows):
    done = [r for r in rows if not r["failure"]]
    failed = {}
    for r in rows:
        if r["failure"]:
            failed[r["failure"]] = failed.get(r["failure"], 0) + 1
    print(f"{label}: {len(done)} of {len(rows)} runs scored"
          + "".join(f", {n} {why}" for why, n in sorted(failed.items())))
    if not done:
        return
    regions = sum(r["regions"] for r in done)
    print(f"  rule found {sum(r['rule_found'] for r in done)}/{regions} "
          f"({sum(r['rule_found'] for r in done) / regions:.3f}), "
          f"map found {sum(r['map_found'] for r in done)}/{regions} ({sum(r['map_found'] for r in done) / regions:.3f}), "
          f"map false pos {sum(r['map_false_pos'] for r in done)}")
    for layout in sorted({r["layout"] for r in done}):
        sel = [r for r in done if r["layout"] == layout]
        n = sum(r["regions"] for r in sel)
        print(f"    layout {layout}: {len(sel)} run{'s' * (len(sel) != 1)}, rule {sum(r['rule_found'] for r in sel)}/{n}, "
              f"map {sum(r['map_found'] for r in sel)}/{n}")

    def mean(key):
        vals = [r[key] for r in done if r.get(key) is not None]
        return f"{np.mean(vals):.2f}" if vals else "-"

    print(f"  mean stops {mean('samples')}, distance {mean('distance_m')} m, time {mean('elapsed_s')} s, "
          f"rmse near hotspots {mean('rmse_near_hotspots_c')} C, metrics recall {mean('metrics_recall')}")
    collisions = [r["collisions"] for r in done if r.get("collisions") is not None]
    returns = [r["return_error_m"] for r in done if r.get("return_error_m") is not None]
    print(f"  collisions {sum(collisions)} in {len(collisions)} runs"
          + (f", return error max {max(returns):.3f} m" if returns else ""))


if __name__ == "__main__":
    sys.exit(main())
