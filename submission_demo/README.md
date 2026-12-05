# Autonomous temperature hotspot mapping: coursework demo

This is the recommended demonstration. It uses three marked medicine storage
rooms, three-level shelves and one shared corridor. It runs the whole task:
unknown-map SLAM, stopped map freeze, Grid Markov localisation, ArUco room
identification, navigation, repeated temperature measurements and return.

The template is pinned to the runtime of the repeated-seed study below: ten
automatic runs (five noise seeds x uniform/adaptive) on Linux, all accepted by
the fifteen independent gates with zero contacts. The sections that follow keep
the earlier Windows and Linux evidence as history. Results hold for the recorded
conditions, not as a guarantee for every seed, machine or changed scene.

Fresh delivery verification on 2 December 2026 passed every one of the fifteen
independent full-mission gates for both policies:

| Policy | Mandatory points | Physical contacts | Real entrance error | Simulated duration |
| --- | --- | --- | --- | --- |
| Uniform | 41/41 | 0 | 0.062 m | 652.320 s |
| Adaptive | 41/41 | 0 | 0.182 m | 669.696 s |

Both confirmed all six installed markers, correctly identified all three rooms,
completed the actual SLAM-to-localisation handoff and returned. Machine-readable
evidence is in `verification.json` and `evidence/fresh_uniform/` or
`evidence/fresh_adaptive/`. These are layout 0, thermal seed 0 and low sensor
noise seed 1. No broader layout/seed certification is implied.

## Re-verification on Linux (2 December 2026)

The pinned runtime above failed on Linux (Webots R2025a, Python 3.13): the
trajectory differed from the Windows run, the W03 door sign 16 was seen in only
two frames before the map handoff (three were required), so 5/6 signs were
confirmed and W03 inspection samples had no room label. Two perception changes
fix this: two sightings that agree within 0.15 m and 20 degrees confirm a sign,
and when a door becomes confirmed late the stored pose trail is replayed so an
earlier crossing still counts. With these changes both policies passed all
fifteen gates on Linux:

| Policy | Mandatory points | Physical contacts | Real entrance error |
| --- | --- | --- | --- |
| Uniform | 35/35 | 0 | 0.179 m |
| Adaptive | 35/35 | 0 | 0.064 m |

Evidence: `evidence/fresh_linux_uniform/`, `evidence/fresh_linux_adaptive/`.
These runs used the perception fix only; the template has since moved to the
runtime in the seed study below. macOS has not been re-run.

## Repeated-seed study (3 December 2026, current template)

The template now uses the same runtime as the factory scene (exploration retry
and turn fixes, route-aware ordering, adaptive refinement). Five noise seeds
(`python run_demo.py --seed N --strategy uniform|adaptive`) per policy, Linux:

| Metric | Uniform | Adaptive |
| --- | --- | --- |
| Accepted (15/15 gates) | 5/5 | 5/5 |
| Physical contacts | 0 | 0 |
| Real entrance error (m) | 0.123 ± 0.064 | 0.126 ± 0.117 |
| Mapping RMSE (m) | 0.114 ± 0.129 | 0.114 ± 0.129 |
| Hotspot recall | 0.80 ± 0.27 | 1.00 ± 0.00 |
| Room-label accuracy | 1.00 | 1.00 |
| Distance to find all hotspots (m), paired seeds 2, 4, 5 | 87.8 ± 12.0 | 60.5 ± 5.2 |

The previous pinned runtime passed 8/10 (seed 3 stalled in a doorway for both
policies). Seed 3 is the hardest condition: mapping RMSE 0.34 m and an adaptive
entrance error of 0.33 m, close to the 0.35 m limit. Evidence and per-run files:
`evidence/seed_study/`. Adaptive refinement adds sampling points only where the
temperature map suggests an unconfirmed hotspot; uniform is unchanged.

All ten runs were repeated on 4 December with the final code (budget and
escape fixes; `evidence/final_code/three_rooms/`): every summary statistic in
the table above came out identical, and `test_delivery.py` checks the pinned
templates against `final_code/three_rooms/three_uniform_seed1_final_code` and `final_code/plant/factory_adaptive_seed1_windows`.

## Pharmaceutical plant (17 regions)

```text
python run_demo.py --scene factory                  # route order (default)
python run_demo.py --scene factory --strategy adaptive
```

The factory template (`factory_template/`, see its README.txt) is derived from
the screenshot-selected plant with geometry changes only: 1.2 m airlock and
sampling doors (were 0.75 m), the five dead-end personnel closets removed, and
four low equipment plinths raised so the safety lidar can see them. The runtime
profile uses single-reference scan tracking, keeps the inflated safety margin
during exploration, and orders samples by drivable route length.

### Final code: three noise seeds per policy (5 December 2026)

Six full missions, `run_demo.py --scene factory --strategy {route,adaptive}
--seed {1,2,3}`, run in parallel on a Windows 11 PC (16 logical cores,
Python 3.13, numpy 2.5.5, OpenCV 5.1.0) after the escape, refresh, staging and
wall-reverse fixes listed below. Evidence: `evidence/final_code/plant/`
(`plant_summary.json`; hotspots scored offline by
`../tools/score_factory_hotspots.py`).

| Seed | Policy | Gates | Contacts | Points | Hotspots / FP | Entrance error | Mapping / inspection RMSE | Sim. time |
|---|---|---|---|---|---|---|---|---|
| 1 | route | **14/15** | 0 | 141/141 | **1/2**, 0 | 0.042 m | 0.284 / 0.124 m | 5601 s |
| 1 | adaptive | 15/15 | 0 | 141/141 | 2/2, 0 | 0.027 m | 0.284 / 0.127 m | 5828 s |
| 2 | route | 15/15 | 0 | 147/147 | 2/2, 0 | 0.105 m | 0.089 / 0.089 m | 7231 s |
| 2 | adaptive | 15/15 | 0 | 147/147 | 2/2, 0 | 0.108 m | 0.089 / 0.092 m | 7371 s |
| 3 | route | 15/15 | 0 | 150/150 | 2/2, 0 | 0.063 m | 0.097 / 0.077 m | 7630 s |
| 3 | adaptive | 15/15 | 0 | 150/150 | 2/2, 0 | 0.042 m | 0.097 / 0.078 m | 7383 s |

Five of six missions passed every gate; all six had zero contacts, sampled
every mandatory point and ended within 0.11 m of the entrance. The failed
gate (route, seed 1) is `all_marked_interiors_correctly_labelled`: no label
was wrong, but after standing 164 s in the W03 doorway (inside the audit's
skipped +/-0.35 m wall band) the robot relabelled W03 0.26 s after its true
pose left the band, and the audit's 1 s transition grace did not restart. The
audit was not changed; see the run's `NOTE.txt`. The mandatory point count
differs per seed because points are laid out on each run's own learned map.

Adaptive found 6/6 hotspots and route order 5/6. Route order's miss (seed 1)
is hotspot B again: its nearest stop was 0.51 m from the centre (hot radius
0.48 m) and read 23.6 C. Three seeds do not support a statistical claim.

Code versions: the seed-1 runs and route seed 2 used the final code
(exploration `d5d885f5`); adaptive seed 2 and both seed-3 runs used the code
before the wall-reverse fix (`6fcd92c8`). That fix only replaces a zero
command during exploration; seed 2's two runs produced the same learned map
(mapping RMSE 0.089 m) and the final-code run logged no reversal. The seed-3
logs (over 1 GB) could not be transferred for the same check.

Failures kept as evidence, each with a NOTE.txt: route seed 2 before the
refresh fix (exploration ended on one rejected map refresh), route seed 3
before the staging fix (inspection began 0.27 m from a rack and timed out),
route seed 1 after the first staging change (that change itself caused a
no_clear_handoff_position failure), and two Windows seed-1 runs before the
wall-reverse fix (no motion for 90 s, 0.28 m from a wall with both turns
blocked).

### Earlier single-seed runs (4 December 2026, cloud)

Two full automatic runs through this launcher, one per policy, passed all
fifteen gates. Both used one noise seed; exploration is identical in the two
(same learned map, mapping RMSE 0.212 m vs 7.55 m for odometry alone).

| Metric | Route order (`evidence/factory_route/`) | Adaptive (`evidence/factory_adaptive/`) |
|---|---|---|
| Gates passed | 15/15 | 15/15 |
| Physical contacts | 0 | 0 |
| Regions entered / signs confirmed | 17/17, 12/12 | 17/17, 12/12 |
| Mandatory points (3 readings each) | 161/161 | 161/161 + 1 refinement |
| Real entrance error | 0.033 m | 0.044 m |
| Hidden hotspots confirmed / false positives | 2/2, 0 | 2/2, 0 |
| Inspection localisation RMSE | 0.096 m | 0.094 m |
| Estimated inspection distance | 519 m | 744 m |
| Simulated time | 6793 s | 8232 s |

In the route run, hotspot B was confirmed by the lattice point at (5.75, 1.85)
reading 25.10 C, 0.10 C over the threshold. The adaptive run read the same point at
23.14 C (different approach heading, off-centre sensor) and confirmed B with a
refinement point at (5.25, 1.55) that read 27.77 C. Adaptive drove further
because it weights warm areas rather than taking the nearest point. This is one
seed per policy and not a statistical comparison.

`evidence/factory_adaptive_before_budget_fix/` keeps the first adaptive run.
It passed all gates but confirmed only 1/2 hotspots: the same refinement point
was 6.75 m away, the fixed 90 s budget per best-effort point ran out with the
robot 0.79 m short, and the next round re-proposed the abandoned cell. The
allowance is now 90 s plus twice the route drive time, and abandoned cells are
not proposed again (`scripts/test_extra_point_allowance.py`). None of the ten
three-room seed runs abandoned a point, so the change cannot alter them;
the complete repeat of the seed study on the final code reproduced every
statistic (see "Repeated-seed study").

Each plant run takes 3.5 to 4.5 wall hours on a 2-core software-rendered
machine. Hotspot scores come from `tools/score_factory_hotspots.py`, which
uses the true field only offline.

## Unmapped moving cart (three rooms)

`python run_demo.py --dynamic-cart` adds a 0.45 m cart to the runtime copy of
the world only. It stays below the floor during mapping, so it is never in the
learned map, then enters at 200 s (exploration ends near 142 s) at the lane end
farther from the robot. It patrols y = -2.0 m between x = -3 and 3 m at
0.15 m/s and yields only when the robot is ahead within 0.75 m.

Five noise seeds per policy, final code (`evidence/final_code/moving_cart/`;
cart motion checked from the truth log by `../tools/check_cart_run.py`):

| Metric | Uniform | Adaptive |
|---|---|---|
| Accepted runs (15/15 gates) / contacts | 5/5, 0 | 5/5, 0 |
| Encounters within 0.8 m (total) / closest centre distance | 10, 0.52 m | 26, 0.50 m |
| Time the cart spent yielding per run | 9.6 +/- 6.9 s | 14.0 +/- 9.8 s |
| Extra mission time vs the same seed without cart | 74 +/- 77 s | 44 +/- 56 s |
| Real entrance error | 0.233 +/- 0.073 m | 0.130 +/- 0.093 m |
| Hotspot recall / false positives | 0.9, 0 | 0.9, 1 |
| Same hotspot result as without the cart | 5/5 | 4/5 |

The one difference is adaptive seed 3: the second hotspot was detected but
placed 0.40 m outside its hot region (0.27 m without the cart); the scorer's
0.35 m tolerance counts this as a miss and a false positive. Seed 3 is the
seed with the poorest map (mapping RMSE 0.34 m) in both conditions.

`evidence/dynamic_cart/failure_uniform_seed3_before_escape_fix/` keeps the
failed run that exposed an inflation-escape bug (36/37 points, 4.27 m from the
entrance, cart not involved); see its NOTE.txt and `scripts/test_escape_band.py`.

## Start

Use Webots R2025a and Python with these packages:

```text
python -m pip install -r requirements.txt
python run_demo.py --show
```

On macOS use `python3` instead of `python`. Webots is detected automatically
at common installation paths; otherwise add `--webots /path/to/webots`.
Each launch writes controller interpreter settings for the Python that launched
the script. No Windows username or interpreter path is required in the package.

For adaptive sampling:

```text
python run_demo.py --strategy adaptive --show
```

Without `--show`, rendering is disabled and the same automatic mission is run
for verification. Rendering is not needed for the sensor camera to operate.
Do not steer manually during an automatic demonstration: manual input cancels
the autonomous mission. The Webots window closes when the observer has recorded
the result. Read the printed PASS/FAIL and the saved results afterwards.

The reference uniform run took 652 simulated seconds and about 9.4 wall minutes
on the tested computer. This is a measured reference, not a deadline promise.
Concurrent simulations and visible rendering may increase wall time.

## Results

Every launch creates a fresh `runs/TIMESTAMP_POLICY/` project. Previous logs and
maps are never silently reused. Important files are:

- `RESULT.txt`: short outcome.
- `acceptance.json`: all fifteen independent gates, including actual contacts,
  real entrance error, complete sampling and correct room identification.
- `run-report.json`: mapping and inspection errors, distance and mission states.
- `demo-results.png`: learned map, estimated paths and measured temperatures
  when Matplotlib is installed (or run `python plot_results.py RUN_DIRECTORY`).
- `logs/slam_*/`: learned maps, graph, trajectory and localisation handoff.
- `logs/inspection_*.json`: temperature readings, detected regions and mission.
- `webots_stdout.txt`, `webots_stderr.txt`: simulator output.

A controller `complete` message alone is insufficient. The launcher exits with
code 0 only when the full independent audit passes. Failed results remain saved.

## What is implemented

- Wheel encoder odometry with configured low noise.
- LiDAR SLAM using point-to-line matching, local submaps and pose-graph solving.
- A learned occupancy map; no world room coordinates are navigation input.
- Frozen-map Grid Markov localisation during inspection.
- Full-body passage validation and live LiDAR/sonar motion guarding.
- Three rooms identified through six ArUco signs.
- Uniform and adaptive ordering of sampling candidates.
- Three repeated temperature readings per point and accessible hotspot reporting.
- Entrance return and independent physical evaluation.

Temperature is simulated from a hidden field. Ground truth is used only to
simulate sensors and evaluate results; it is not given to the estimator or planner.

## Experiment scope

The two demo commands each build a fresh map. Their results must not be presented
as a controlled paired strategy comparison. The main repository retains the
paired experiment tools, dynamic-obstacle acceptance evidence and reports.
Three compact layout assets are included under `layouts/`; only layout 0 is
the primary accepted demo. Layouts 1 and 2 need their own physical validation.
The proposal's full three-layout/five-seed study is not established by one demo.

`compare_runs.py UNIFORM_RUN ADAPTIVE_RUN --output OUTPUT_DIRECTORY` exports
descriptive hotspot recall and room-accuracy results, plus recall curves. It
records whether the learned maps, candidates, first sample and conditions match.
It does not turn a single condition into evidence of general policy superiority.

The pharmaceutical plant has one accepted run per policy (see "Pharmaceutical
plant" above), with one noise seed. Earlier factory attempts, including the
adaptive run before the budget fix, are kept as failures and are not removed.

## Recovery

If a launch fails, keep its result directory. Check `controller_error.txt` and
the two Webots output files. Re-run the launcher to create a new attempt;
do not delete or rename a failed result into a pass. Default wall timeout is
30 minutes; it stops only the process tree owned by that launch.

`python run_demo.py --prepare-only` creates a project without opening Webots.
This is useful when selecting the world manually. It does not validate a mission.
