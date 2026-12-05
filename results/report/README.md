# Recorded results behind the report

These are the result files of the runs reported in the paper, so the tables
can be checked without re-running Webots. The raw robot and ground-truth logs
(up to 1.4 GB per factory run) and the SLAM maps are not kept here; the
commands in the main README regenerate them. Fig. 1 and the true positions
quoted for single stops (for example the 0.73 m in Sec. V-B) need those logs.

## Five-room experiment (Table I, Fig. 2, Sec. V-A/B)

| File | Contents |
| --- | --- |
| `five_room/layout0_results.json` | runner output for layout 0, seeds 0-4 (Windows) |
| `five_room/layout1_results.json`, `layout2_results.json` | runner output for layouts 1 and 2 (macOS) |
| `five_room/coverage_layout{0,1,2}.json` | Monte Carlo detection probability on the true stop positions, 0.8 m lattice |
| `five_room/spacing056_layout0_results.json` | the 0.56 m lattice re-run, layout 0, seeds 0-2 |
| `five_room/coverage_spacing056_layout0.json` | the same Monte Carlo check for the 0.56 m re-run |

Table I, the paired tests and Fig. 2 come straight from the three results files:

```sh
python tools/summarise_strategies.py ../summary \
  results/report/five_room/layout0_results.json \
  results/report/five_room/layout1_results.json \
  results/report/five_room/layout2_results.json
```

`../summary/summary.md` then holds the table and the paired differences
(distance 28.8 m, 95% CI 22.7-35.2 m, Wilcoxon p = 6.1e-05), and
`recall_vs_distance.png` is Fig. 2.

## Factory layouts (Table II, Sec. V-C, VI)

| Folder | Run |
| --- | --- |
| `factory_layout1/clean` | layout1 without odometry/LiDAR noise |
| `factory_layout1/noise_s1`, `noise_s2`, `noise_s3` | layout1 with low noise, seeds 1-3 |
| `factory_layout_a/no_noise` | layout_a full mission without noise |
| `factory_layout_a/field_fixed`, `field_s1`-`field_s4` | layout_a inspections from a saved map: the committed field and `hotspot_seed` 1-4 |

Each folder has the audit result (`factory-acceptance.json`, 15 checks) and
the robot's `inspection.json` (stops, readings and reported hotspots). For the
field runs, which start from a saved map, 12 checks apply. Their first audit
had no list of mandatory points for this mode (`"mandatory": null`), so the
three completeness checks failed; `factory-acceptance-rechecked.json` repeats
the audit with the 385 mandatory points, and all 12 checks pass. Both files
are kept. The layout1 folders also keep
`exploration.json` and the `noise.json` that was used.

The field folders also keep `from_map.json`, the saved map and home position
each inspection started from. `factory_layout_a/check_hotspots.py` rebuilds
the true hotspots of each field from
`config/factory_layouts/layout_a/temperature_field.json` (the committed list,
or `hotspot_seed` 1-4) and matches them to the reported ones:

```sh
python results/report/factory_layout_a/check_hotspots.py
```

Its output is kept in `factory_layout_a/hotspot_matches.txt`: all 10 true
hotspots are found, the largest distance is 0.81 m, and no report is left
unmatched.

## SLAM ablation (Table III, Sec. V-D)

`slam_ablation/replay_full.txt`, `replay_no_loop_search.txt` and
`replay_no_manhattan.txt` are the outputs of `tools/replay_slam.py` on the
first 5000 s of a low-noise layout1 mapping run; `odometry_only_error.txt` is
the output of `tools/odometry_only_error.py` on the same run.

## Failure analysis (Sec. VI)

`failure_analysis/failure_evidence.txt` summarises the two failed low-noise
layout1 runs from their ground-truth and robot logs: for seed 2 the SLAM error
every 100 s during mapping (`seed2_mapping_error.csv`), the robot's own and the
true return error and the abandoned W02 points; for seed 3 every logged sample
from 9175 s to 9245 s, with the estimate, the truth, the filter's peak
probability and position s.d., and the health state
(`seed3_localisation_window.csv`).

## Source manifests

`source_manifests/` holds the file hashes each batch recorded when it started.
The Windows and macOS five-room manifests list the same files; their hashes
differ only because of line endings, and match once those are normalised.
