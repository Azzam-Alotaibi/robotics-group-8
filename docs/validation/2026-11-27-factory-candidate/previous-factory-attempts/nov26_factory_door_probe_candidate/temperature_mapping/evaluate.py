"""Scores a temperature map against the true field. Offline only."""
import json
import math

import numpy as np

from .heat_map import connected_regions


def load_field(path):
    """The field file with the hotspots the simulator really uses: with a
    hotspot_seed set they come from simulated_sensors/hotspot_generator.py,
    not from the fixed list in the file."""
    with open(path) as f:
        field = json.load(f)
    if field.get("hotspot_seed") is not None:
        from simulated_sensors.hotspot_generator import generate_hotspots
        field = dict(field, hotspots=generate_hotspots(field["random_hotspots"], field["hotspot_seed"]))
    return field


def true_temperature(field, x, y):
    """Same formula as simulated_sensors/temperature_field.py."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    t = np.full(np.broadcast(x, y).shape, float(field["base_temperature_c"]))
    for h in field["hotspots"]:
        t = t + h["peak_rise_c"] * np.exp(-((x - h["x_m"]) ** 2 + (y - h["y_m"]) ** 2) / (2 * h["radius_m"] ** 2))
    return t


def hot_radius(field, hotspot):
    """Radius within which one hotspot on its own is above threshold."""
    need = field["threshold_c"] - field["base_temperature_c"]
    if hotspot["peak_rise_c"] <= need:
        return 0.0
    return hotspot["radius_m"] * math.sqrt(2 * math.log(hotspot["peak_rise_c"] / need))


def true_hot_regions(field, xs, ys, mask=None):
    """Above-threshold regions of the true field on the map grid."""
    gx, gy = np.meshgrid(xs, ys)
    t = true_temperature(field, gx, gy)
    hot = t >= field["threshold_c"]
    if mask is not None:
        hot &= mask
    out = []
    for cells in connected_regions(hot):
        r, c = np.array(cells).T
        k = int(np.argmax(t[r, c]))
        out.append({"cells_xy": np.column_stack([xs[c], ys[r]]),
                    "peak_xy": (float(xs[c[k]]), float(ys[r[k]]))})
    return out


def evaluate_map(heat_map, field, mask=None, tolerance=0.5):
    """Map errors, and how many true hot regions the map finds.

    A hotspot in the map counts if its peak is within tolerance of a true
    region, closest pairs first, one match per region.
    """
    gx, gy = np.meshgrid(heat_map.xs, heat_map.ys)
    truth = true_temperature(field, gx, gy)
    use = np.ones_like(truth, bool) if mask is None else mask
    err = (heat_map.mean - truth)[use]
    near = np.zeros_like(use)
    for h in field["hotspots"]:
        near |= np.hypot(gx - h["x_m"], gy - h["y_m"]) <= 3 * h["radius_m"]
    near &= use

    threshold = field["threshold_c"]
    regions = true_hot_regions(field, heat_map.xs, heat_map.ys, mask)
    found = heat_map.hotspots(threshold, mask)
    pairs = sorted((float(np.min(np.hypot(*(reg["cells_xy"] - f["peak_xy"]).T))), i, j)
                   for i, f in enumerate(found) for j, reg in enumerate(regions))
    used_f, used_r, matches = set(), set(), []
    for d, i, j in pairs:
        if d <= tolerance and i not in used_f and j not in used_r:
            used_f.add(i)
            used_r.add(j)
            matches.append((i, j))

    est_hot = heat_map.hot_cells(threshold, use)
    true_hot = (truth >= threshold) & use
    union = int((est_hot | true_hot).sum())
    return {
        "rmse_c": float(np.sqrt(np.mean(err ** 2))),
        "rmse_near_hotspots_c": float(np.sqrt(np.mean((heat_map.mean - truth)[near] ** 2))) if near.any() else None,
        "max_abs_err_c": float(np.max(np.abs(err))),
        "true_regions": len(regions),
        "found_hotspots": len(found),
        "matched": len(matches),
        "recall": len(matches) / len(regions) if regions else None,
        "false_positives": len(found) - len(matches),
        "peak_errors_m": [math.dist(found[i]["peak_xy"], regions[j]["peak_xy"]) for i, j in matches],
        "hot_area_iou": int((est_hot & true_hot).sum()) / union if union else None,
        "length_scale_m": heat_map.length_scale,
    }
