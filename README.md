# Robotics Group 8

## Coursework demonstration

Use [submission_demo](submission_demo/README.md) for the delivery-focused
three-room demonstration. It contains a pinned runtime from a complete accepted
SLAM-to-return mission, a portable launcher, independent PASS/FAIL evaluation,
and Windows/macOS setup instructions. Start with `python submission_demo/run_demo.py --show`.
The same launcher runs the 17-region pharmaceutical plant with
`python submission_demo/run_demo.py --scene factory`; its accepted runs and the
scene changes are documented in submission_demo/README.md. The older factory
worlds described below are historical and were never accepted.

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
M saves a stopped SLAM snapshot; H freezes the learned map and switches to
Grid Markov in the same frame. N/B then start uniform/adaptive known-map
inspection. Manual movement or Space cancels inspection. See the
[integration instructions](docs/integration.md) for failure states and limitations.

E starts autonomous frontier exploration on the current mapping session.
`--auto` chains exploration, a stopped map handoff, sampling and return.
The separate `worlds/pharmaceutical_plant_autonomous.wbt` uses the factory
configuration; the original factory world keeps manual startup. See
[autonomy and experiment instructions](docs/autonomy.md) for reproducible paired
Webots runs and the measured validation limits.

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
The compact three-room runner enables `slam.submap_keyframes = 5`: recent accepted
scans form a local tracking target in the last reference frame. Rejected scans
do not supply submap geometry, and the target is rebuilt after graph corrections.
Other scenes retain single-reference tracking unless explicitly configured.
Exact spatial indexing and batched local-normal estimation reduce matching cost;
neither supplies simulator poses or changes the ICP acceptance thresholds.

The relative singular-value threshold now defaults to `0.1` in both the SLAM
pipeline and standalone ICP. This more conservative weak-direction test reduces
false travel constraints from noisy parallel-wall normals. An explicit
`slam.observability_ratio` overrides it; saved summaries record the effective
value. Accepted scans and loops retain their geometric information matrix,
including correlations and weak directions, instead of assigning every full-rank
match isotropic confidence from its residual alone. Beam contributions are
averaged because neighbouring points are correlated. These weights remain an
approximation, not calibrated uncertainty bounds. Noisy-corridor regressions
are in `scripts/test_slam_noise_observability.py`.

Optional `slam.optimise_every_keyframes` (integer >= 5; default disabled) applies
existing graph constraints online with at most three solver iterations at that
keyframe interval. It adds CPU cost and needs scene-specific physical validation;
the three-room runner exposes it as `--graph-interval`. It never uses simulator
coordinates or alters the fixed first-pose frame. Summaries record both the
interval and number of online graph solves.

```bash
python3 -m pip install -r requirements.txt
```

The shared requirements file covers SLAM, localisation and plotting. Webots
supplies its own `controller` module.

The map uses metres, radians and a frame anchored at the first observed robot
pose. It follows the occupancy schema in [the localisation handoff](docs/localisation.md).
`summary.json` contains the final pose, approximate covariance and suggested
initialisation widths for Grid Markov localisation. These uncertainty estimates
depend on configured noise assumptions and are not calibrated accuracy bounds.

SLAM is enabled in `worlds/temperature_mapping.wbt` and
`worlds/pharmaceutical_plant.wbt` through the `robot_interface` controller's
`--slam` argument. Install the requirements into the Python interpreter configured
in Webots. Start the simulation and click the 3D view. W/S and A/D provide manual control.
Press M to stop and save a map snapshot. Save before resetting or closing Webots,
because forced controller termination can bypass Python cleanup. With the
`--slam` argument removed, the sensor and driving controller needs no extra dependencies.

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
5,000-keyframe limit, and map creation rejects more than four million cells.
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

Webots and Python project for autonomous temperature hotspot mapping.

## Integrated factory scene

Open `worlds/pharmaceutical_plant.wbt` in Webots R2025a. The 112 x 56 m
factory retains 62 functional spaces, 82 passage openings, shelves, textures
and room metadata from `room-models`. Its active robot is Letian's Pioneer3dx
with the `robot_interface` Python controller.

Click the 3D view after the one-second settling period. Hold W/S to move at
0.12 m/s, A/D to turn at 0.5 rad/s, or Space to stop. Releasing keys stops.
The controller provides wheel encoder odometry, 2D LiDAR, camera access and
timestamped schema-v1 JSONL logs in `logs/`. The directional braking guard
retains a rear blind sector. Known-map inspection is a separate prototype.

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

## Scope and setup

Odometry and LiDAR noise use `odometry_level` and `lidar_level` in
`config/noise.json`. The hidden 2D temperature field and receiver are implemented
through `environment_supervisor`. Map-based inspection now has two sampling
orders; autonomous exploration and full-factory/multi-layout evaluation remain pending.

Configure a working Python 3 interpreter in Webots. The baseline sensor controller
uses the standard library and Webots' controller module; SLAM and localisation
also need the dependencies in `requirements.txt`. SLAM was exercised with Python 3.15.2.
Official PROTO URLs are pinned to R2025a and need internet access or a cache.
Generated recordings, GUI settings and Python build files are ignored.
