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


# a small hotspot halfway between two grid points: both read about 24 C
HOTSPOT = (1.9, 1.3)


def temperature(x, y, hotspot=HOTSPOT, peak=8., radius=.5):
    return 20. + peak * math.exp(-((x - hotspot[0]) ** 2 + (y - hotspot[1]) ** 2) / (2 * radius ** 2))


def run(mission, rng, limit=20000, blocked=(), drive=False):
    """Move the robot to each target in turn and feed it readings: straight
    onto it, or with drive=True in a line at 0.1 m per step, so the readings
    on the way change. Targets in blocked are never reached, like a spot
    under a shelf."""
    pose, now = (1.1, 1.1, 0.), 0.
    for _ in range(limit):
        if mission.target is not None and mission.target not in blocked:
            x, y = mission.goal_point(mission.target)
            step = math.dist(pose[:2], (x, y))
            if drive and step > .1:
                x = pose[0] + (x - pose[0]) * .1 / step
                y = pose[1] + (y - pose[1]) * .1 / step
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

    # a shelf seen only by its four posts: the pocket between them looks like
    # free floor, and the nearest reachable cell to the grid point next to it
    # is in there
    data = np.array(room().data)
    for x, y in ((14, 11), (20, 11), (14, 13), (20, 13)):
        data[y, x] = 1
    shelf = InspectionMission(GridMap(data, .2, (0., 0.)), (1.1, 1.1, 0.), spacing_m=1.2, snap_margin=True)
    pocket = [c for c in shelf.reachable if 14 < c[0] < 20 and 11 <= c[1] <= 13]
    inside = [c for c in shelf.snapped if 14 < c[0] < 20 and 11 <= c[1] <= 13]
    check("no snapped point between shelf posts", len(pocket) > 0 and not inside,
          f"{len(pocket)} reachable cells in the pocket, snapped {sorted(shelf.snapped)}")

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

    # a hotspot further from the grid: stops alone leave too little warm
    # evidence for refinement, the readings taken while driving give enough
    far = (1.9, 1.9)
    temperature.__defaults__ = (far, 8., .5)
    stops = run(InspectionMission(room(), (1.1, 1.1, 0.), spacing_m=1.2, refine_rounds=3, reading_sd_c=.05),
                rng, drive=True)
    moving = run(InspectionMission(room(), (1.1, 1.1, 0.), spacing_m=1.2, refine_rounds=3, reading_sd_c=.05,
                                   en_route_readings=True), rng, drive=True)
    temperature.__defaults__ = (HOTSPOT, 8., .5)
    found = [s for s in moving.samples if s["confirmed_above_threshold"]]
    check("en-route readings lead refinement to it",
          not any(s["confirmed_above_threshold"] for s in stops.samples) and moving.state == "complete"
          and len(found) > 0 and min(math.dist(s["position_m"], far) for s in found) < .35
          and not any(s["confirmed_above_threshold"] for s in moving.samples if not s["refinement"]),
          f"stops only: {len(stops.refinement_cells)} refinement point(s); with en-route readings "
          f"({len(moving.en_route)}): {len(moving.refinement_cells)}, {len(found)} confirmed")
    off = InspectionMission(room(), (1.1, 1.1, 0.), spacing_m=1.2)
    run(off, rng, drive=True)
    check("en-route readings off by default", off.en_route == [], f"{len(off.en_route)} readings")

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
