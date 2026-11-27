"""Checks for the temperature map and its scoring.

Run from the repository root:
    python3 temperature_mapping/tests/test_heat_map.py
"""
import json
import math
import os
import sys
import tempfile

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from temperature_mapping.evaluate import evaluate_map, hot_radius, load_field, true_temperature  # noqa: E402
from temperature_mapping.heat_map import build_heat_map, connected_regions, inside_hull, min_distance, sample_arrays  # noqa: E402
import sampling_spacing  # noqa: E402
import sampling_layouts  # noqa: E402
from temperature_mapping.refine import refinement_points  # noqa: E402

FIELD = load_field(os.path.join(ROOT, "config", "temperature_field.json"))
failures = 0


def check(name, ok, detail=""):
    global failures
    failures += not ok
    print(f"{name}: {detail}  {'ok' if ok else 'FAIL'}")


def grid_samples(field, bounds, spacing, rng, readings=3):
    x0, x1, y0, y1 = bounds
    out = []
    for x in np.arange(x0 + spacing / 2, x1, spacing):
        for y in np.arange(y0 + spacing / 2, y1, spacing):
            t = true_temperature(field, x, y) + rng.normal(0, field["sensor_noise_c"], readings)
            out.append({"position_m": [float(x), float(y)], "readings_c": t.tolist()})
    return out


def main():
    rng = np.random.default_rng(0)

    # sample input: records and tuples, noise variance shrinks with readings
    xy, t, var = sample_arrays([{"position_m": [1, 2], "readings_c": [20, 21, 22]}, (3, 4, 25.0)], 0.2)
    check("sample input", xy.tolist() == [[1, 2], [3, 4]] and t.tolist() == [21, 25]
          and np.allclose(var, [0.04 / 3, 0.04]), f"{t.tolist()} {np.round(var, 4).tolist()}")

    # region labelling
    mask = np.zeros((5, 6), bool)
    mask[0:2, 0:2] = True
    mask[3, 3:6] = True
    mask[4, 0] = True
    sizes = sorted(len(r) for r in connected_regions(mask))
    check("4-connected regions", sizes == [1, 3, 4], str(sizes))

    # hot radius: the factory value matches tools/hotspot_coverage.py
    r = [round(hot_radius(FIELD, h), 3) for h in FIELD["hotspots"]]
    check("hot radius", r == [0.970, 0.970, 0.970], str(r))

    # with a hotspot_seed the hotspots come from the generator, the same each time
    with open(os.path.join(ROOT, "config", "temperature_field.json")) as f:
        config = json.load(f)
    fixed = [(h["x_m"], h["y_m"]) for h in config["hotspots"]]
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "field.json")
        with open(path, "w") as f:
            json.dump(dict(config, hotspot_seed=7), f)
        first, again = load_field(path)["hotspots"], load_field(path)["hotspots"]
    placed = [(h["x_m"], h["y_m"]) for h in first]
    check("seeded hotspots", first == again and placed != fixed and 1 <= len(placed) <= 4,
          f"{len(placed)} hotspot(s) at {placed}")

    # nothing warm: flat map at ambient, no hotspots
    flat = [(x, y, 20.0 + rng.normal(0, 0.2)) for x in range(5) for y in range(5)]
    hm = build_heat_map(flat, (0, 5, 0, 5), 0.1, 0.2)
    check("ambient only", hm.hotspots(25.0) == [] and abs(hm.ambient - 20) < 0.2 and hm.sd is None,
          f"ambient {hm.ambient:.2f}, hotspots {len(hm.hotspots(25.0))}")

    # dense samples around one factory hotspot: map close to the truth
    h = FIELD["hotspots"][0]
    bounds = (h["x_m"] - 4, h["x_m"] + 4, h["y_m"] - 4, h["y_m"] + 4)
    hm = build_heat_map(grid_samples(FIELD, bounds, 0.5, rng), bounds, 0.1, FIELD["sensor_noise_c"])
    m = evaluate_map(hm, FIELD)
    check("dense map", m["recall"] == 1 and m["false_positives"] == 0 and m["peak_errors_m"][0] <= 0.15
          and m["rmse_near_hotspots_c"] < 0.15,
          f"recall {m['recall']}, peak err {m['peak_errors_m'][0]:.2f} m, rmse near {m['rmse_near_hotspots_c']:.3f} C")
    # the posterior sd is small next to samples and larger between them
    check("map sd", hm.sd is not None and float(hm.sd.min()) < 0.2 and float(hm.sd.max()) > float(hm.sd.min()),
          f"sd {hm.sd.min():.3f} to {hm.sd.max():.3f} C")

    # one warm sample at the edge of the sampled area: the mean runs on past it
    # into the corner, but hotspots stay inside the area the samples cover
    h = sampling_spacing.COMPACT["hotspots"][0]
    one = dict(sampling_spacing.COMPACT, hotspots=[h])
    pts = np.array([(1.9, 1.0), (0.7, 0.85), (-0.35, 1.0), (1.75, -1.4), (0.8, -1.5), (-0.4, -1.3), (-1.6, -1.35)])
    temps = true_temperature(one, pts[:, 0], pts[:, 1])
    hm = build_heat_map([(x, y, t) for (x, y), t in zip(pts, temps)], (-3, 3, -2.5, 2.5), 0.1, 0.1)
    peaks = [p["peak_xy"] for p in hm.hotspots(25.0)]
    far = max((min_distance([p], pts) for p in peaks), default=0.0)
    inside = inside_hull(np.array(peaks).reshape(-1, 2), pts, tol=0.1).all()
    check("hotspots stay near samples", bool(peaks) and inside and far <= hm.length_scale,
          f"{len(peaks)} hotspot(s), furthest peak {far:.2f} m from a sample")
    hull_test = inside_hull(np.array([[0.0, 0.0], [5.0, 0.0], [0.5, 0.95]]), np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]))
    check("convex hull test", hull_test.tolist() == [True, False, True], str(hull_test.tolist()))

    # fixed hyperparameters are used as given
    hm = build_heat_map(grid_samples(FIELD, bounds, 1.0, rng), bounds, 0.2, 0.2, length_scale=1.0, signal_sd=8.0)
    check("given hyperparameters", (hm.length_scale, hm.signal_sd) == (1.0, 8.0))

    # spacing study: without noise, recall of the confirm rule is the chance
    # that a random grid puts a point inside each hot disc
    def cover(radius, s, n=400):
        g = (np.arange(n) + 0.5) / n * s
        gx, gy = np.meshgrid(g, g)
        return float((np.hypot(np.minimum(gx, s - gx), np.minimum(gy, s - gy)) <= radius).mean())

    field = dict(sampling_spacing.COMPACT, sensor_noise_c=1e-6)
    radii = [hot_radius(field, h) for h in field["hotspots"]]
    for s in (0.75, 1.2):
        res = [sampling_spacing.run_window(field, (-3, 3, -2.5, 2.5), s, rng) for _ in range(300)]
        sim = sum(r["confirm_found"] for r in res) / sum(r["regions"] for r in res)
        want = float(np.mean([cover(r_, s) for r_ in radii]))
        # 300 trials x 2 regions: about 0.03 sd at these rates
        check(f"confirm recall at {s} m, no noise", abs(sim - want) <= 0.06, f"sim {sim:.3f}, geometry {want:.3f}")
    check("full coverage limit", math.isclose(math.sqrt(2) * min(radii), 0.754, abs_tol=0.001),
          f"{math.sqrt(2) * min(radii):.3f} m")

    # refinement: warm samples around a hotspot nobody has confirmed get one
    # extra point near it; once a sample there is confirmed, none
    h = sampling_spacing.COMPACT["hotspots"][1]
    one = dict(sampling_spacing.COMPACT, hotspots=[h])
    ring = [(h["x_m"] + 0.7 * math.cos(a), h["y_m"] + 0.7 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 6, endpoint=False)]
    far = [(x, y) for x in (-1.0, 1.0, 2.5) for y in (-2.0, -1.0, 2.0)]
    pts = np.array(ring + far)
    temps = true_temperature(one, pts[:, 0], pts[:, 1])
    hm = build_heat_map([(x, y, t) for (x, y), t in zip(pts, temps)], (-3, 3, -2.5, 2.5), 0.1, 0.1)
    extra = refinement_points(hm, pts, np.empty((0, 2)), 25.0)
    near = [math.dist(p, (h["x_m"], h["y_m"])) for p in extra]
    check("refine finds the unconfirmed hotspot", len(extra) == 1 and near[0] < 0.3,
          f"{len(extra)} point(s), {near[0] if near else float('nan'):.2f} m from the centre")
    extra = refinement_points(hm, pts, np.array([[h["x_m"], h["y_m"]]]), 25.0)
    check("refine stops once confirmed", extra == [], f"{len(extra)} point(s)")

    # robot map of the layouts: start reachable, grid points clear of walls
    rng2 = np.random.default_rng(2)
    worst = math.inf
    for layout in (0, 1, 2):
        robot = sampling_layouts.RobotMap(layout, rng2)
        pts = robot.points(sampling_layouts.stride_of(0.8), (0, 0), snap=True)
        boxes, _ = sampling_layouts.walls(layout)
        worst = min(worst, float(sampling_layouts.box_distance(pts[:, 0], pts[:, 1], boxes).min()))
        check(f"layout {layout} start reachable", robot.can_reach(*sampling_layouts.SPAWN))
    check("points clear of walls", worst > sampling_layouts.RADIUS, f"closest {worst:.2f} m")

    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
