# Temperature map and sampling spacing

Owner: Kaiyu Feng. Code in `temperature_mapping/`, the spacing study in
`tools/sampling_spacing.py`, results in `results/temperature/`.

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
| 1.00 | 30 | 0.930 | 1.000 | 0.14 / 0.63 |
| 1.20 | 21 | 0.754 | 0.876 | 0.22 / 0.50 |
| 1.50 | 13 | 0.540 | 0.591 | 0.41 / 0.92 |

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

## Maps from the Webots runs

```
python3 tools/temperature_from_runs.py logs/experiments_static/results.json --plots logs/temperature_plots
```

Reads the `results.json` of `scripts/run_inspection_experiments.py`, builds a
map from each run's samples and prints, per run, how many hot regions the
inspection rule and the map find, with the map errors. `--plots` saves the
true field next to the map for each run. Rows go to `results/temperature/runs.csv`.

## Limitations

- No walls or shelves in the study. On the real map, grid points in the
  inflated margin around obstacles are dropped, so coverage near walls is worse.
- The fitted length scale comes out longer than the hotspot radius (mostly
  0.8 m against 0.55 to 0.65 m in the compact field, 1.25 to 1.5 m against
  1.0 m in the factory), so the map flattens the peaks a bit.
- Over 2000 samples the sd is skipped, as it costs n squared per cell.

## Tests

```
python3 temperature_mapping/tests/test_heat_map.py
```
