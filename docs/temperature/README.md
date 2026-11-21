# Temperature map and sampling spacing

Owner: Kaiyu Feng. Code in `temperature_mapping/` and the sampling options in
`integration/inspection.py`; the studies and the scoring of Webots runs in
`tools/sampling_spacing.py`, `tools/sampling_layouts.py` and
`tools/temperature_from_runs.py`; results in `results/temperature/`.

## Temperature map

`build_heat_map` fits a Gaussian process to the inspection samples and gives
the mean temperature and its sd on a grid (0.1 m by default). Samples can be
the records from the inspection mission (`position_m`, `readings_c`) or
`(x, y, temperature)` tuples. The noise of a sample is the sensor sd squared
over its number of readings.

The prior mean is the median sample. Length scale and signal sd are chosen by
marginal likelihood on the samples within 3 m of a warm one (more than 3
sensor sd above the median). With no warm samples the map is flat.
`HeatMap.hotspots(threshold)` gives the regions at or above the threshold
with their peak, centre and area.

Hotspots only count inside the area the samples cover: the convex hull of the
samples, and within one length scale of one. This came out of scoring the
validation runs in `docs/validation/`: in a layout 0 run a single warm sample
sat near a wall and the fitted mean kept rising past it into the corner, so
the map put the hotspot peak about a metre beyond the last sample.

```python
from temperature_mapping import build_heat_map
hm = build_heat_map(mission.samples, (x0, x1, y0, y1), resolution=0.1, noise_sd=0.2)
hm.hotspots(25.0)
```

`evaluate.evaluate_map(hm, field)` compares a map with the true field: RMSE
(overall and within 3 radii of the hotspots), how many true hot regions it
finds (peak within 0.5 m), false positives, peak error and the overlap (IoU)
of the hot areas. Only this offline part reads the field file.

## Sampling spacing

```
python3 tools/sampling_spacing.py --field compact --trials 400
python3 tools/sampling_spacing.py --field factory --trials 100
```

A square grid at a random offset, 3 noisy readings per point. Hotspots are
found either by the inspection rule (all 3 readings at or above 25 C, point
within 0.35 m of the hot region) or by the temperature map. There are no
walls or shelves, so this is the best case for each spacing.

For every hotspot to have a grid point inside it the spacing has to be at
most sqrt(2) times the smallest hot radius: 1.37 m for the factory field
(as `tools/hotspot_coverage.py` gives) and 0.75 m for the compact layout
field, where the second hotspot is above 25 C only within 0.53 m.

Compact layout field, sensor noise 0.1 C, 400 grids:

| Spacing (m) | Points | Found by inspection rule | Found by map | Map peak error median / max (m) |
| --- | --- | --- | --- | --- |
| 0.75 | 53 | 1.000 | 1.000 | 0.10 / 0.14 |
| 0.90 | 37 | 0.966 | 1.000 | 0.10 / 0.22 |
| 1.00 | 30 | 0.930 | 1.000 | 0.14 / 0.41 |
| 1.20 | 21 | 0.754 | 0.876 | 0.22 / 0.50 |
| 1.50 | 13 | 0.540 | 0.585 | 0.41 / 0.85 |

Factory field, sensor noise 0.2 C, a 10 m square around each of the 3
hotspots, 100 grids:

| Spacing (m) | Points per square | Found by inspection rule | Found by map | Map peak error median / max (m) |
| --- | --- | --- | --- | --- |
| 1.20 | 69 | 1.000 | 1.000 | 0.10 / 0.14 |
| 1.37 | 54 | 0.997 | 1.000 | 0.10 / 0.22 |
| 1.50 | 44 | 0.970 | 1.000 | 0.10 / 0.28 |

At 1.37 m the rule still misses now and then: the nearest point can be right
at the edge of the hot region, where noise takes one of the readings under
25 C. The map does better because it interpolates between warm points nearby.
At 1.2 m, the spacing the compact runs use now, the rule finds 75% of the
hotspots and the map 88%. The map grid is 0.1 m, so peak errors of 0.10 to
0.14 m are just the grid.

## With the walls of the compact layouts

```
python3 tools/sampling_layouts.py --trials 100
```

The open floor study above is a best case. This one picks points the way
`integration/inspection.py` does: on a 0.2 m map, cells whose indices are
multiples of the stride (spacing rounded up to whole cells, so 0.75 m becomes
0.8 m), clear of walls by the 0.32 m radius plus half a cell diagonal, and
reachable from the start. Walls, partitions and shelf posts are those of the
three compact layouts. Hot regions only count where a robot centre can be, as
in `integration/metrics.py`. Three ways of sampling:

- grid: those points as they are
- snap: also, for each grid point on open floor inside the wall margin, the
  nearest reachable cell within half a stride, preferring one whose eight
  neighbours are reachable too (off the very edge of the margin), unless a
  point is already close
- refine: snap, then up to 3 rounds of extra points
  (`temperature_mapping/refine.py`): for each region where the map says a
  hotspot may be (mean + 2 sd at or above 25 C, mean at least 1 C above
  ambient) with no confirmed point within 0.35 m, one point at its hottest
  reachable cell, cells the samples cover first and off the margin edge if possible

Layouts 0 to 2, 100 random map origins each:

| Spacing (m) | Sampling | Points | Found by inspection rule | Found by map |
| --- | --- | --- | --- | --- |
| 0.6 | grid | 28.3 | 0.958 | 0.960 |
| 0.6 | snap | 43.9 | 1.000 | 1.000 |
| 0.8 | grid | 15.7 | 0.915 | 0.923 |
| 0.8 | snap | 32.0 | 1.000 | 1.000 |
| 1.0 | grid | 10.3 | 0.792 | 0.807 |
| 1.0 | snap | 20.3 | 0.958 | 0.993 |
| 1.0 | refine | 20.4 | 0.998 | 0.998 |
| 1.2 | grid | 6.9 | 0.608 | 0.635 |
| 1.2 | snap | 14.3 | 0.927 | 0.975 |
| 1.2 | refine | 14.5 | 0.995 | 0.998 |

The grid rows move by up to 0.03 between runs of the study with different
random streams, which is about the Monte Carlo spread at 300 runs.

Even at 0.6 m the grid misses 4% of the hotspots. Most of it is layout 2,
where a partition runs through the first hotspot: the wall margin takes out
the points next to it, and in about one map in six no point is left near
the part of the hotspot above the partition. The rest is noise at the edge of a
region. Snapping costs a lot of extra points, because the margin is a large
part of these small rooms. Refining after a 1.2 m pass finds almost every
hotspot with about half the points of a 0.6 m grid. The robot map here is
built from the known walls, not from SLAM, so it has no mapping errors.

## In the inspection mission

`integration/inspection.py` has these options, all off by default so the
existing runs are unchanged:

- `snap_margin`: also sample the nearest reachable cell for each grid point
  that falls on open floor inside the wall margin (the "snap" above)
- `refine_rounds`: after the grid, up to this many rounds of extra points
  from the temperature map (the "refine" above)
- `en_route_readings`: keep a temperature reading every `en_route_spacing_m`
  (0.2 m) while driving between points. They go into the temperature map and
  so into refinement, but a hotspot still counts as confirmed only from the
  three readings at a stop. Without them, a hotspot with no warm stop nearby
  leaves refinement nothing to go on; in the first Webots runs refinement was
  never triggered for that reason.
- `reading_sd_c`: sensor sd per reading, used by the map
- `extra_point_budget_s` (90 s): how long the robot may try to reach a
  snapped or refinement point before dropping it. The map can show free floor
  where the robot can't go: in the first Webots run with snapping, one point
  landed under the shelf, whose bottom board is below the lidar plane, and the
  robot spent the rest of the 30 minutes trying to reach it. Grid points have
  no budget, so runs without these options behave as before.

The same candidate points are used for both strategies, and refinement works
the same way for both, so uniform and adaptive stay comparable. Samples taken
at refinement points have `"refinement": true`. The mission summary also
lists `snapped_cells`, `refinement_cells`, `abandoned_cells`,
`en_route_readings` and `map_hotspots`, the hotspots in the temperature map
of all readings (map frame).

The experiment runner takes `--snap`, `--refine N` and `--en-route`, for example

```
python scripts/run_inspection_experiments.py --webots <webots> --output logs/exp_snap_refine --layouts 0 1 2 --seeds 5 --noise low --speed 0.25 --spacing 1.2 --snap --refine 3 --en-route
```

and passes the field's sensor noise to the mission as `reading_sd_c` (the
sensor spec only; the hotspots stay hidden).

## Maps from the Webots runs

```
python3 tools/temperature_from_runs.py logs/experiments_static/results.json --plots logs/temperature_plots
```

Reads the `results.json` of `scripts/run_inspection_experiments.py`, builds a
map from each run's samples (and its en-route readings, if it kept them) and
prints, per run, how many hot regions the inspection rule and the map find,
with the map errors. `--plots` saves the
true field next to the map for each run. Rows go to `results/temperature/runs.csv`.

### Webots runs at 1.2 m

Layouts 0 and 1, seed 0, noise low, 0.25 m/s, both strategies, so 4 runs and
8 hot regions per row (`results/temperature/webots_1.2_layouts01.csv`).
Layout 2 is missing: its mapping run ended with `disconnected_frontiers`.

| Sampling | Stops per run | Found by inspection rule | Found by map | Map peak error max (m) | RMSE near hotspots (C) |
| --- | --- | --- | --- | --- | --- |
| grid | 6-7 | 4/8 | 4/8 | 0.50-0.58 | 2.9-3.0 |
| snap + refine 3 | 11-15 | 7/8 | 7/8 | 0.22-0.36 | 2.5-3.0 |
| snap + refine 3 + en-route | 10-15 | 8/8 | 8/8 | 0.10-0.58 | 0.7-1.8 |

- The snap + refine runs had the 90 s budget but not the en-route readings or
  the preference for cells off the margin edge. Their gain came from snapping
  alone: refinement found nothing to do.
- With en-route readings each run kept over a hundred readings on the way,
  the map error near hotspots fell from about 3 C to 0.7-1.8 C, and
  refinement added a point in both layout 0 runs.
- Points dropped as unreachable: the one under the shelf in every snap run,
  and in layout 1, with its partition, up to 4 more.
- The layout 1 adaptive run of the en-route group came back as `no_result`
  although its `inspection_*.json` was complete, so layout 1 was run again on
  its own (`snap_refine_moving_1.2_l1` in the `source` column). Its uniform
  run gave exactly the same numbers as the first time; the table uses the
  rerun for layout 1.
- One seed and two layouts are too few to call this a result; the full
  comparison is 3 layouts x 5 seeds.

## Limitations

- The open floor study has no walls. The walled study builds the robot map
  from the known walls, so it has no SLAM error, and it can't see that the low
  shelf board blocks the robot; only the Webots runs show that.
- The Webots comparison so far is one seed on two layouts. Layout 2 failed
  in mapping, and one run came back as `no_result` from the runner although
  the robot had finished (see above).
- The fitted length scale comes out longer than the hotspot radius (mostly
  0.8 m against 0.55 to 0.65 m in the compact field, 1.25 to 1.5 m against
  1.0 m in the factory), so the map flattens the peaks a bit.
- Over 2000 samples the sd is skipped, as it costs n squared per cell.

## Tests

```
python3 temperature_mapping/tests/test_heat_map.py
python3 temperature_mapping/tests/test_inspection_sampling.py
```
