# Robotics Group 8

[GitHub repository](https://github.com/Azzam-Alotaibi/robotics-group-8) ·
[Technical report](docs/submission/Technical%20Report.pdf) ·
[Declaration of AI use](docs/submission/Declaration%20of%20AI%20Use.pdf)

This project simulates a Pioneer 3-DX in Webots that is placed in an unknown
building, maps it with our own LiDAR pose-graph SLAM, re-localises on the
frozen map with a Grid Markov filter, identifies rooms from ArUco door signs,
samples a hidden temperature field and returns to its starting point. Our
research question is whether temperature-guided (adaptive) ordering of the
inspection points finds hotspots as reliably as a uniform sweep while driving
less. The commands for every result in the report are under
[Reproducing the reported results](#reproducing-the-reported-results), and the
recorded result files behind the report are in
[`results/report/`](results/report/README.md).

A 3-minute demo video is in [`media/group8_demo.mp4`](media/group8_demo.mp4):
Webots recordings of mapping and adaptive inspection in the five-room layout,
replays of the logged runs (uniform against adaptive, and a full factory
mission) and the main results.

## Quick start

1. Install Git, Python 3.13 and [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a).
   Webots needs internet access or a populated cache for the assets used by
   the worlds. The [experiment notes](#reproducing-the-reported-results)
   list the simulator versions used for the report.
2. Clone the repository and change into it.

   ```sh
   git clone https://github.com/Azzam-Alotaibi/robotics-group-8.git
   cd robotics-group-8
   ```

3. Create a virtual environment and install the dependencies from
   [`requirements.txt`](requirements.txt).

   Use these commands on macOS and Linux.

   ```sh
   python3.13 -m venv .venv
   .venv/bin/python -m pip install -r requirements.txt
   ```

   Use these commands on Windows.

   ```powershell
   py -3.13 -m venv .venv
   .\.venv\Scripts\python.exe -m pip install -r requirements.txt
   ```

4. In Webots, open **Preferences**, select **General** and set **Python command**
   to the absolute path of the virtual environment's Python executable
   (`.venv/bin/python` on macOS and Linux, or `.venv\Scripts\python.exe` on
   Windows). Webots supplies the `controller` module when it launches a world.
   [Webots Python setup guide](https://github.com/cyberbotics/webots/blob/R2025a/docs/guide/using-python.md#installation)
5. Open a world from the table in Webots and start the simulation.

| World | Startup |
| --- | --- |
| [Small autonomous demo](worlds/inspection_demo_autonomous.wbt) | Runs the autonomous mission in a compact scene. |
| [Autonomous factory](worlds/pharmaceutical_plant_autonomous.wbt) | Explores, saves a learned map, switches to localisation, inspects using uniform sampling, and attempts to return. |
| [Manual factory](worlds/pharmaceutical_plant.wbt) | Starts with keyboard control and SLAM enabled. |

Click the 3D view before using the keyboard in the manual world.

| Key | Action |
| --- | --- |
| W / S | Drive forwards or backwards. |
| A / D | Turn left or right. |
| Space | Stop and cancel active exploration or inspection. |
| E | Start frontier exploration while mapping. |
| M | Stop and save a SLAM snapshot. |
| H | Stop, freeze the learned map and switch to Grid Markov localisation. |
| N / B / R | After the handoff, start uniform, adaptive or route-order sampling, respectively. |

Save a snapshot before resetting or closing Webots. Closing the simulator can
interrupt controller cleanup. See the [integration guide](docs/integration.md)
for startup checks, cancellation and failure states.

## Run the experiments

The commands behind every result in the report, including the factory runs,
the spacing check and the SLAM ablation, are collected under
[Reproducing the reported results](#reproducing-the-reported-results).
Run these commands from the repository root. Use the virtual environment's
Python executable wherever an example uses `python` or `python3`. Replace
`/path/to/webots` with the simulator executable. On macOS, a standard install
uses `/Applications/Webots.app/Contents/MacOS/webots`. On Windows, use the
path to `webots.exe`. Choose a new output directory for each batch.
The runner builds one map per layout and seed.
Uniform and adaptive policies share that map, the restored physical starting
pose and the temperature field.

### Compact layouts

```sh
python3 scripts/run_inspection_experiments.py \
  --webots "/path/to/webots" --output logs/paired-compact \
  --layouts 0 1 2 --seeds 5 --noise low --speed 0.25 --spacing 1.2
python3 scripts/report_inspection_experiments.py logs/paired-compact/results.json
```

### Five-room temperature sweep

Table I and Figure 2 compare uniform and adaptive sampling on three five-room
layouts, with five seeds per layout. The route policy provides a distance-based
reference. Each layout and seed uses one map, starting pose and temperature
field for all three policies. The reported trials used Webots R2025a on
Windows 11 for layout 0 and an R2025b nightly build on macOS for layouts 1 and 2.

```sh
python3 scripts/run_inspection_experiments.py \
  --webots "/path/to/webots" --output logs/paired-five-room \
  --five-rooms --proposal-sweep --layouts 0 1 2 --seeds 5 \
  --strategies uniform adaptive route --noise low \
  --speed 0.12 --spacing 0.8 --map-resolution 0.1 \
  --limit 1800 --wall-timeout 1800
python3 scripts/report_inspection_experiments.py logs/paired-five-room/results.json
python3 scripts/summarise_inspection_runs.py logs/paired-five-room \
  --csv logs/paired-five-room/all-policies.csv
```

The wall-clock timeout is 30 minutes per Webots launch. The separate
`--limit` sets a simulation-time budget in seconds. To split the sweep across
machines, run `--layouts 0` on Windows and `--layouts 1 2` on macOS, each
with its own output directory. Run the reporting commands for each directory.

The sweep rotates hotspot counts and thermometer noise across seeds. The
paired reporter writes the uniform and adaptive results to `summary.json`,
`results.csv` and `results.png`. The raw `results.json` and the all-policy CSV
also include the route runs. In the report, uniform and adaptive each finished
15 of 15 inspections. Route finished 14 of 15, so its averages use those
14 completed runs.

See the [experiment guide](docs/autonomy.md#reproducible-experiments) for the
compact moving-cart scenario and the [whole-factory procedure](docs/full_factory_acceptance.md)
for running and auditing a single continuous factory attempt.

## Repository layout

| Folder | What is in it |
| --- | --- |
| `controllers/robot_interface/` | the robot controller run in every world: SLAM, localisation, exploration, inspection and return |
| `slam/` | LiDAR pose-graph SLAM (ICP, loop search, Manhattan heading prior, occupancy mapping) |
| `localisation/` | Grid Markov localisation on the frozen map |
| `integration/` | exploration, navigation, inspection policies, localisation guard and recovery, metrics |
| `perception/` | ArUco door-sign detection and room tracking |
| `temperature_mapping/` | Gaussian-process temperature map and refinement points |
| `simulated_sensors/` | odometry, LiDAR and thermometer noise models, hotspot generator |
| `controllers/environment_supervisor/` | hidden temperature field and ground-truth logging (evaluation only) |
| `config/` | inspection, SLAM, noise and temperature settings; `factory_layouts/` holds the large layouts |
| `worlds/` | Webots worlds: five-room and compact scenes, factory layouts, ArUco evaluation worlds |
| `scripts/` | experiment runners (`run_inspection_experiments.py`, `run_factory_layout.py`), the factory audit, and the test suite (`test_*.py`) |
| `tools/` | analysis of logged runs: summaries and figures, coverage checks, SLAM replay, marker tools |
| `docs/` | component guides; `docs/validation/` keeps dated development runs, most of them on earlier code |
| `results/` | evaluation tables for ArUco, localisation and temperature mapping; `results/report/` holds the result files behind the report |

Older baselines (`worlds/robotics.wbt`, `worlds/temperature_mapping.wbt`, `controllers/sensor_check/`, `data/samples/`) are listed under Retained baselines below; the reported results do not use them.

## Reproducing the reported results

All results in the report come from `main` at commit `3b573e4`, in fast
mode without rendering. Two parts reuse data recorded at earlier commits, as
the report states: the layout_a hotspot-field runs inspect from an earlier
map, and the SLAM ablation replays an earlier logged run (both described
below). Five-room layout 0, the factory layout1 runs and the spacing check
ran on Windows 11 with Webots R2025a and Python 3.13. Five-room layouts 1
and 2 and the layout_a runs ran on macOS (Apple silicon) with a Webots
R2025b nightly build (commit 5ee4135). The source manifests of both
machines match once line endings are normalised.
Run every command from the repository root. Each five-room batch writes
`source_manifest.json` and each factory run writes `source-manifest.json`.
Both list the hashes of the source files the run used, so runs of the same
kind can be compared to confirm they used the same code. On macOS, use `python3` where these commands say `python`.

The result files of the reported runs are kept in
[`results/report/`](results/report/README.md), so the tables can be checked
without re-running Webots.

### Uniform, adaptive and route sampling (five-room layouts)

```sh
python scripts/run_inspection_experiments.py --webots "/path/to/webots" \
  --output ../small_five --layouts 0 1 2 --seeds 5 --seed-start 0 \
  --noise low --proposal-sweep --five-rooms \
  --strategies uniform adaptive route --port 1400
```

Each (layout, seed) pair maps once and then runs every strategy on that
map with the same hotspots and thermometer noise. The layouts can be split
across machines with `--layouts` and a different `--port`; every machine
should use the same seeds. To summarise one or more batches:

```sh
python tools/summarise_strategies.py ../summary ../small_five/results.json [more results.json]
python tools/plot_paths.py ../small_five/layout_0_seed_2 ../small_five/results.json ../summary/paths.png
python tools/five_room_coverage.py ../small_five/results.json ../small_five ../summary/coverage.json
```

`summarise_strategies.py` writes `runs.csv`, `summary.md` (pooled recall with
Wilson intervals, paired differences with bootstrap intervals and Wilcoxon
tests) and two figures. `five_room_coverage.py` places random hotspots with
the experiment's own generator and estimates how many of them the visited
stops can confirm; it needs the `ground_truth_*.jsonl` logs.

The grid spacing check repeats layout 0, seeds 0-2, with a 0.56 m grid.
The finer grid has more stops, so the uniform runs need more than the
default 1800 s limits:

```sh
python scripts/run_inspection_experiments.py --webots "/path/to/webots" \
  --output ../small_spacing056b --layouts 0 --seeds 3 --seed-start 0 \
  --noise low --proposal-sweep --five-rooms \
  --strategies uniform adaptive --spacing 0.56 \
  --limit 4000 --wall-timeout 7200 --port 1500
python tools/five_room_coverage.py ../small_spacing056b/results.json ../small_spacing056b ../summary/coverage_056.json
```

### Whole-factory runs (layout1)

```sh
python scripts/run_factory_layout.py --layout layout1 --strategy route \
  --noise none --port 1800 --output ../final5_clean --webots "/path/to/webots"
python scripts/run_factory_layout.py --layout layout1 --strategy route \
  --noise low --port 1820 --output ../final5_noise_s1 --webots "/path/to/webots"
```

The noisy runs for seeds 2 and 3 are the same command after setting
`"seed"` in `config/noise.json` to 2 or 3 (the lidar uses that seed plus
one); restore the file afterwards. Each run folder gets a
`factory-acceptance.json` with the 15 acceptance gates. The simulated
temperature field is `config/factory_layouts/layout1/temperature_field.json`,
which holds three fixed hotspots, so these runs differ only in odometry and
lidar noise.

Hotspot coverage of the factory grid, from the clean run's logs:

```sh
python tools/factory_coverage.py ../final5_clean
```

### Whole-factory runs (layout_a)

```sh
python scripts/run_factory_layout.py --layout layout_a --strategy route \
  --noise none --port 1840 --output ../layout_a_clean --webots "/path/to/webots"
```

The five hotspot-field runs skip exploration and inspect from a saved map:
add `--from-map` with the `slam_*` folder from the `logs` of a completed
layout_a run. The first field is the committed
`config/factory_layouts/layout_a/temperature_field.json`; the other four set
`hotspot_seed` in that file to 1, 2, 3 and 4. The report's runs used a map
built at commit `7fe2026`. Route order ignores temperature, so all five
follow the same path.

### SLAM ablation

The mapping phase of a noisy factory run can be replayed offline with and
without parts of SLAM. The report's Table III replays the first 5000 s of an
earlier low-noise layout1 run (seed 1) recorded before `3b573e4`; the logs
of any low-noise layout1 run can be replayed the same way, for example:

```sh
python tools/replay_slam.py ../final5_noise_s1/logs --until 4999
python tools/replay_slam.py ../final5_noise_s1/logs --until 4999 --set loop_search=false
python tools/replay_slam.py ../final5_noise_s1/logs --until 4999 --set manhattan_heading=false
python tools/odometry_only_error.py ../final5_noise_s1/logs/robot_data_*.jsonl ../final5_noise_s1/logs/ground_truth_*.jsonl 4999
```

On Windows, give the full file names instead of `*` in the last command.

## Shared controller integration

The factory enables `--slam --rooms` in the Pioneer3dx `robot_interface`.
Current worlds include a central full-circle low-plane `safety lidar` to observe shelf boards
below the primary lidar. The updated configurations require that device; update
the world and controller together and rebuild frozen maps. Navigation uses the
combined-height map; primary-lidar localisation uses `primary_lidar_map.json`.
The compact default uses a 0.1 m map. The autonomous factory uses
[its own inspection configuration](config/inspection_factory.json).

## SLAM

The `slam/` package implements 2D LiDAR SLAM with NumPy and sparse SciPy graph solves. It uses point-to-line
ICP, wheel-odometry constraints, pose-graph optimisation, loop closure and
ray-traced occupancy mapping. It does not use a SLAM library or simulator pose.

The map uses metres, radians and a frame anchored at the first observed robot
pose. It follows the occupancy schema in [the localisation handoff](docs/localisation.md).
`summary.json` contains the final pose, approximate covariance and suggested
initialisation widths for Grid Markov localisation. These uncertainty estimates
depend on configured noise assumptions and are not calibrated accuracy bounds.

Each saved snapshot creates a new `logs/slam_TIMESTAMP_N/` directory containing
`map.json`, `trajectory.json`, `graph.json` and `summary.json`. Recording replay
and plotting remain available through `replay`, `save_run` and `plot_run` in
`slam/io.py`.

For later reading, follow the files in this order:

1. `geometry.py` converts scans and poses between coordinate frames.
2. `matching.py` estimates motion by aligning scan points with local wall lines.
3. `pipeline.py` selects keyframes, rejects unreliable matches and checks revisits.
4. `graph.py` adjusts the trajectory to satisfy odometry, scan and loop constraints.
5. `mapping.py` rebuilds free, occupied and unknown cells using the corrected poses.

The standalone SLAM defaults require 8 cm of movement or 0.08 radians of rotation;
the shared controller uses the explicit thresholds in its inspection config. Missing readings
are ignored; finite maximum-range readings clear space without adding an
obstacle. A rejected scan is placed with odometry. By default it adds no
occupancy evidence; with `allow_odometry_mapping`, which the factory
configuration enables, it clears free space along its rays at reduced weight
but never marks obstacles.
Webots R2025a uses bin-centre ray angles, verified against
[its LiDAR source](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/src/webots/nodes/WbLidar.cpp).

Loop closure searches nearby older poses with similar headings and requires
forward and reverse scan agreement. It cannot recover arbitrary lost positions,
and repeated room geometry can still be ambiguous. Long featureless walls may
provide too little information to correct every motion direction. With
`allow_degenerate`, rank-two corridor matches constrain only observable directions
and leave corridor-axis motion to odometry. Loop closure keeps strict full-rank
checks. Graphs over 200 poses use sparse solves. The factory configuration has a
20,000-keyframe limit, and map creation rejects more than four million cells.
Full-factory physical coverage requires the separate runtime evidence described
in the autonomy guide; code and scale tests alone do not establish it.

Validation on 17 November 2026 used 11 SLAM checks, the nine existing localisation
tests, both retained recordings and four synthetic closed routes. Synthetic
position RMSE was 0.033-0.037 m versus 0.283-0.306 m for biased odometry.
Temporary SLAM test scripts and simulation fixtures were removed after validation.

Three live Webots R2025a room runs exercised the production controller and M-key
map export. A separate supervisor supplied ground truth only to the evaluator.
The saved, optimised trajectories had these timestamp-matched position errors:

| Encoder input | Keyframes | SLAM RMSE | Odometry RMSE |
| --- | ---: | ---: | ---: |
| Clean | 113 | 0.0096 m | 0.0412 m |
| 12% encoder scale bias | 126 | 0.0364 m | 0.4324 m |
| Integrated medium odometry noise | 118 | 0.0184 m | 0.1887 m |

Each run detected one loop closure, with no unmatched timestamps or elevated
obstacle contacts. The final medium-noise map also loaded and initialised the
existing Grid Markov filter. These are small-room results, not factory accuracy.

## ArUco room identification

Door markers, their detection and the room labels are described in
[docs/aruco/README.md](docs/aruco/README.md). `worlds/pharmaceutical_plant.wbt`
has two ArUco markers beside each internal warehouse and quarantine door, 22 in
all. They are thin textured boards with no physics, and nothing else in the
scene was changed by marker placement. The shared controller now calls
`RoomPerception` with `--rooms`; marker mapping starts after the H handoff.

## Localisation component

The fixed-map Grid Markov component and its tests are described in
[docs/localisation.md](docs/localisation.md). This addition includes synthetic
evaluation and a separate Webots test scene. The shared controller now supports
the frozen-map handoff with H.

## Integrated factory scene

The report's two large layouts are `worlds/factory_layout1.wbt` (layout1)
and `worlds/factory_layout_a.wbt` (layout_a), run through
`scripts/run_factory_layout.py` as shown above. `worlds/factory_layout2.wbt`
and the full plant described below are earlier scenes that the report does
not use.

Open `worlds/pharmaceutical_plant.wbt` in Webots R2025a. The 112 x 56 m
factory retains 62 functional spaces, 82 passage openings, shelves, textures
and room metadata from `room-models`. Its active robot is Letian's Pioneer3dx
with the `robot_interface` Python controller.

The controller records wheel odometry, LiDAR and other sensor data as
timestamped JSONL in `logs/`. After a learned-map handoff, the same controller
runs known-map inspection and handles return to the entrance.

See the [factory guide](docs/factory_scene/README.txt),
[floor plan](docs/factory_scene/factory_floorplan.svg), and
[integration validation](docs/factory_scene/integration_validation.md).
Older factory validation reports apply to superseded robot configurations.
The factory is a conceptual research environment, not a validated GMP design.

## Validation and limits

- **Five-room experiment (Table I).** Over 3 layouts × 5 seeds with low
  noise, all 30 uniform and adaptive inspections completed without contact
  and returned within 0.35 m. Both policies found 27 of 29 hotspot regions;
  adaptive ordering cut inspection distance by 27.3% and time by 26.9% on
  average. Route completed 14 of 15.
- **Static compact layouts.** Our audit accepted 18 inspection
  outcomes across three layouts. The largest measured physical return error
  was 0.271 m. [Static validation records](docs/validation/2026-11-23-navigation-regressions/README.md)
- **Compact moving-cart study.** All 30 planned inspection runs passed the
  navigation checks on the tested Windows configuration. The
  largest measured return error was 0.302 m. Earlier campaigns retained
  failed outcomes. [Moving-cart results and audit command](docs/validation/2026-11-26-translation-five-seed-dynamic/README.md)
- **Whole factory.** On layout1 the final code passed all 15 acceptance
  gates without noise and with low noise on seed 1. With low noise on seeds 2
  and 3 it failed 2 and 3 gates. In seed 2 the SLAM position error during
  mapping grew from 0.40 m to 1.56 m between 900 s and 1200 s; inspection then
  localised on the offset map, and the robot stopped 1.71 m from its start
  while estimating 0.08 m. In seed 3 one wrong scan correction moved the
  localisation estimate by 1.1 m during inspection; the guard stopped the
  robot and the mission ended with 443 of 469 points sampled.
  On layout_a the clean run passed all 15 gates, and the five hotspot-field
  runs from a saved map passed all 12 gates that apply to them.
  The acceptance procedure checks a continuous mission for room visits,
  mandatory samples, body contacts and measured return to the starting point.
  [Procedure and retained attempts](docs/full_factory_acceptance.md)

The [validation archive](docs/validation) contains earlier runs and their
platform-specific results.

## Retained baselines

`worlds/temperature_mapping.wbt` retains Letian's Pioneer3dx room scene.
`worlds/robotics.wbt` retains the original TurtleBot3Burger world and its
built-in default controller. Pioneer3dx controllers cannot be assigned to the
TurtleBot without adapting device names and dimensions.

[Letian's handoff](docs/letian-handoff.txt), `controllers/sensor_check/` and
`data/samples/` are preserved. Selecting `sensor_check` on a Pioneer3dx starts
an automatic 90-degree turn test. Old samples are not recordings of the factory.

## Simulation inputs

Configure the simulated wheel odometry and LiDAR noise in
[`config/noise.json`](config/noise.json). The environment supervisor simulates
the hidden temperature field and sends temperature readings to the robot.
Generated recordings and local Webots settings are ignored by Git.
