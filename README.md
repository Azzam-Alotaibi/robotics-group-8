# Robotics Group 8

This project simulates a Pioneer 3-DX that maps a factory, identifies rooms,
samples temperatures and returns to its starting point.

## Quick start

1. Install Webots R2025a. The worlds use Webots assets pinned to that release,
   so Webots needs internet access or a populated asset cache.
2. From the repository root, install the dependencies using the same Python
   3 interpreter that Webots uses.

   ```sh
   python3 -m pip install -r requirements.txt
   ```

   Replace `python3` with the path to that interpreter if needed. Webots
   supplies the Python `controller` module. The repository records
   Python 3.15.2 in [`.python-version`](.python-version). The retained Windows
   moving-cart study used Python 3.13.9.
3. Open a world in Webots and start the simulation.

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

Run these commands from the repository root with the dependencies installed.
Replace `/path/to/webots` with the Webots executable and choose a new output
directory for each batch. The runner builds one map per layout and seed.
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

```sh
python3 scripts/run_inspection_experiments.py \
  --webots "/path/to/webots" --output logs/paired-five-room \
  --five-rooms --proposal-sweep --layouts 0 1 2 --seeds 5 \
  --noise low --speed 0.25 --spacing 1.2 --map-resolution 0.05 \
  --limit 3600 --wall-timeout 10800
python3 scripts/report_inspection_experiments.py logs/paired-five-room/results.json
```

The sweep varies the number and placement of heat sources and the thermometer
noise across seeds. The reporter writes `summary.json`, `results.csv` and
`results.png` alongside the raw `results.json`. Inspect the attempt counts and
exclusions in `summary.json` before comparing the policies.

See the [experiment guide](docs/autonomy.md#reproducible-experiments) for the
compact moving-cart scenario and the [whole-factory procedure](docs/full_factory_acceptance.md)
for running and auditing a single continuous factory attempt.

## Shared controller integration

The factory enables `--slam --rooms` in the Pioneer3dx `robot_interface`.
Current worlds include a central full-circle low-plane `safety lidar` to observe shelf boards
below the primary lidar. The updated configurations require that device; update
the world and controller together and rebuild frozen maps. Navigation uses the
combined-height map; primary-lidar localisation uses `primary_lidar_map.json`.
The compact configuration now uses a 0.1 m
map. See the [23 November investigation](docs/validation/2026-11-23-navigation-regressions/README.md)
for the changed experiment protocol and targeted verification status.
The [25 November guard-feedback report](docs/validation/2026-11-25-guard-feedback/README.md)
records the subsequent stop-latch and turning fixes. A separate
[reported Mac rerun](docs/validation/2026-11-25-mac-rerun/README.md) records the
team's cross-platform confirmation and cold-start failures, with provenance.
The [26 November moving-cart acceptance](docs/validation/2026-11-26-dynamic-obstacles/README.md)
records six paired dynamic successes and three checkpoint regressions after
tightening estimated entrance stopping from 12 cm to 8 cm. The physical return
limit remains 35 cm; the failed baseline is retained separately.
The autonomous factory uses [its own inspection configuration](config/inspection_factory.json).
See the [autonomy guide](docs/autonomy.md) for the mission sequence, outputs and
experiment setup.

The [whole-factory acceptance procedure](docs/full_factory_acceptance.md)
provides an isolated runner and independent physical audit. Full-factory
acceptance remains pending; compact-layout results do not establish it.

Measured outcomes and remaining failures are recorded in the
[19 November validation report](docs/validation/2026-11-19/README.md).
Later tracking recovery, physical site boundaries and moving-actor checks are
documented in the [recovery follow-up](docs/validation/2026-11-19-recovery/README.md).
The [20 November control audit](docs/validation/2026-11-20-control-audit/README.md)
records the earlier motion, localisation and entrance-return fixes, including
failed intermediate trials and the limits of whole-factory validation.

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
obstacle. A rejected scan uses odometry and does not add occupancy evidence.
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
the frozen-map handoff with H; full-factory accuracy remains unvalidated.
The baseline integration notes below describe
the original shared scene.

## Integrated factory scene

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
