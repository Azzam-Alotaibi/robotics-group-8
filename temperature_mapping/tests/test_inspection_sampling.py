"""Checks the snap and refinement options of the inspection mission.

The robot is moved straight onto each target, so only the choice of points
and the sampling are tested, not the driving.

Run from the repository root:
    python3 temperature_mapping/tests/test_inspection_sampling.py
"""
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
from integration.inspection import InspectionMission  # noqa: E402
from localisation import GridMap  # noqa: E402

failures = 0


def check(name, ok, detail=""):
    global failures
    failures += not ok
    print(f"{name}: {detail}  {'ok' if ok else 'FAIL'}")


def room(partition=False):
    """6 x 5 m room on a 0.2 m map, walls all round, optionally a partition."""
    data = np.zeros((25, 30))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    if partition:
        data[13, 3:18] = 1
    return GridMap(data, .2, (0., 0.))


# a small hotspot between the grid points: the nearest one reads about 24.5 C
HOTSPOT = (1.75, 1.6)


def temperature(x, y, hotspot=HOTSPOT, peak=8., radius=.5):
    return 20. + peak * math.exp(-((x - hotspot[0]) ** 2 + (y - hotspot[1]) ** 2) / (2 * radius ** 2))


def run(mission, rng, limit=5000, blocked=()):
    """Put the robot on each target in turn and feed it readings. Targets in
    blocked are never reached, like a spot under a shelf."""
    pose, now = (1.1, 1.1, 0.), 0.
    for _ in range(limit):
        if mission.target is not None and mission.target not in blocked:
            x, y = mission.goal_point(mission.target)
            pose = (float(x), float(y), 0.)
        t = temperature(*pose[:2]) + rng.normal(0, .05)
        mission.update(pose, [], [], t, now)
        now += .1
        if mission.state in ('complete', 'incomplete'):
            break
    return mission


def main():
    # default options: the same points as before
    grid = room(partition=True)
    plain = InspectionMission(grid, (1.1, 1.1, 0.), spacing_m=1.2)
    stride = 6
    expected = sorted(p for p in plain.reachable if p[0] % stride == 0 and p[1] % stride == 0)
    check("defaults unchanged", sorted(plain.candidates) == expected and plain.snapped == [],
          f"{len(plain.candidates)} points")

    # snap: extra points on reachable cells, not on top of grid points
    snap = InspectionMission(grid, (1.1, 1.1, 0.), spacing_m=1.2, snap_margin=True)
    extra = snap.snapped
    ok = (set(plain.candidates) <= set(snap.candidates) and len(extra) > 0
          and all(c in snap.reachable for c in extra)
          and all(math.dist(c, p) >= stride / 2 for c in extra for p in plain.candidates))
    check("snap adds reachable points", ok, f"{len(plain.candidates)} + {len(extra)} points")
    # every lattice point on open floor now has a point within half a stride
    gaps = []
    for y in range(0, grid.height, stride):
        for x in range(0, grid.width, stride):
            if grid.free[y, x] and any((x + dx, y + dy) in snap.reachable
                                       for dx in range(-3, 4) for dy in range(-3, 4)):
                gaps.append(min(math.dist((x, y), p) for p in snap.candidates))
    check("open floor covered", max(gaps) <= math.hypot(3, 3) + 1e-9, f"furthest {max(gaps) * .2:.2f} m")

    # refinement: the grid misses a small hotspot between its points
    rng = np.random.default_rng(0)
    base = run(InspectionMission(room(), (1.1, 1.1, 0.), spacing_m=1.2), rng)
    refined = run(InspectionMission(room(), (1.1, 1.1, 0.), spacing_m=1.2, refine_rounds=3, reading_sd_c=.05), rng)
    hit = [s for s in refined.samples if s["confirmed_above_threshold"]]
    check("grid alone misses the hotspot", base.state == "complete"
          and not any(s["confirmed_above_threshold"] for s in base.samples),
          f"{len(base.samples)} samples, state {base.state}")
    check("refinement confirms it", refined.state == "complete" and len(hit) > 0 and all(s["refinement"] for s in hit)
          and min(math.dist(s["position_m"], HOTSPOT) for s in hit) < .35,
          f"{len(refined.samples) - len(base.samples)} extra sample(s), "
          f"{len(refined.refinement_cells)} refinement point(s) over {refined.refine_round} round(s)")

    # a snapped point the robot can't get to is dropped after its budget,
    # and the mission still finishes; grid points have no budget
    stuck = InspectionMission(room(partition=True), (1.1, 1.1, 0.), spacing_m=1.2, snap_margin=True,
                              extra_point_budget_s=20.)
    blocked = stuck.snapped[0]
    run(stuck, rng, blocked={blocked})
    check("unreachable extra point dropped", stuck.state == "complete" and stuck.abandoned == [blocked]
          and len(stuck.samples) == len(stuck.candidates) - 1,
          f"state {stuck.state}, dropped {stuck.abandoned}, {len(stuck.samples)} of {len(stuck.candidates)} sampled")

    # the summary carries the map hotspots and stays valid json
    summary = refined.summary(0.)
    text = json.dumps(summary)
    peaks = summary["map_hotspots"] or []
    check("summary", "snapped_cells" in summary and "abandoned_cells" in summary and len(peaks) > 0
          and math.dist(peaks[0]["peak_xy"], HOTSPOT) < .35 and len(text) > 0,
          f"{len(peaks)} map hotspot(s), peak at {peaks[0]['peak_xy'] if peaks else None}")

    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
