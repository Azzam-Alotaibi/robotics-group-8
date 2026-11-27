# Grid Markov localisation

The shared controller now has an explicit H-key frozen-SLAM-map handoff; see
[integration.md](integration.md). The estimator implementation below is retained.
The integration accumulates cell/bin-sized motion before histogram prediction
and propagates pending encoder motion between updates. Small-room live testing
does not establish full-factory accuracy or recovery from lost localisation.
The factory configuration adds bounded-window tracking on the global map;
see [autonomy.md](autonomy.md) for probability-preservation checks and limits.

The inspection configurations enable optional consensus beam skipping. A
concentrated tracking prior can reject returns that fewer than 30% of its
probability mass place within 0.3 m (or 1.5 sensor sigmas) of a known wall.
This prevents a nearby moving obstacle from accumulating false static-wall
evidence. A broad initial belief still uses all beams. If fewer than six
consistent beams remain, the observation is reported as `sensor_mismatch` and
the predicted belief is retained. Missing/max-range handling is unchanged.
The log includes used/skipped beam counts and filter confidence. This is a
robustness measure, not proof of kidnapped-robot recovery or full-factory accuracy.

## Health telemetry

The shared controller adds `localisation_health` inside each `pose_estimate`
record during inspection. Counters describe correction activity, not measured
pose accuracy or a calibrated safety score. The monitor reports status; the
inspection guard below uses it to pause and resume the mission.

- `correction_attempts` and `accepted_corrections` count actual filter calls.
  An accepted correction has status `corrected` and at least one used beam;
  this does not prove that its pose is correct.
- `consecutive_uncorrected_scans` counts consecutive rejected or empty updates.
- `last_attempt_time_s`, `last_correction_time_s` and `correction_age_s` use
  simulation seconds. The age advances between scan updates.
- `distance_since_correction_m` accumulates encoder path increments, including
  reverse travel and small movements between histogram predictions. It is not
  ground-truth distance. Pure rotation does not increase it.
- `last_scan_status`, `used_beams` and `skipped_beams` describe the latest attempt.

Correction time, age and distance are null until the first accepted correction.
A successful correction resets age, distance and the uncorrected-scan streak.
A new handoff or checkpoint restart starts new counters. Reading/logging the
telemetry never adds a scan or changes the filter belief.

Run `python scripts/test_localisation_health.py` for telemetry tests, including
real-pipeline scan gating and checkpoint restart. These are offline checks;
this telemetry addition has not yet been verified in a fresh Webots mission.

### Detecting missing corrections

This checks whether localisation is still getting useful LiDAR updates. It
tracks the time and distance travelled without a correction, and how many
scans in a row were empty or rejected. If any limit is reached, it marks
localisation as `degraded`. The inspection guard below uses this status to decide when to pause.

The log shows one of three states:

- `awaiting_correction`: waiting for the first accepted LiDAR correction.
- `tracking`: a correction has been accepted and no limit has been reached.
- `degraded`: at least one limit has been reached. `reasons` explains which one.

`tracking` does not guarantee that the estimated position is right. These
checks only tell us whether corrections are still being accepted.

The starting limits are 3 seconds, 0.75 metres, or 6 uncorrected scans in a row.
The guard uses these limits now, but they still need live Webots validation.
To change them, add this entry to the inspection configuration:

```json
"localisation_health": {
  "max_correction_age_s": 3.0,
  "max_uncorrected_distance_m": 0.75,
  "max_uncorrected_scans": 6
}
```

Time and distance must be positive, finite numbers. The scan limit must be a
positive whole number. Reaching a limit counts, so exactly 3 seconds triggers
`correction_timeout` with the default settings. The other reasons are
`uncorrected_travel` and `uncorrected_scan_streak`.

Time and encoder distance keep increasing between scans. Empty and rejected
scans increase the streak; writing a log entry does not. Before the first
correction, counting starts at the first localisation update. These values
are logged as `uncorrected_duration_s` and `uncorrected_travel_m`. The older
`correction_age_s` and `distance_since_correction_m` fields stay null until
there has been a correction.

An accepted correction resets the counters and clears the reasons. This does
not mean recovery has been confirmed. The recovery checks below require several good scans before resuming movement. A new map handoff or checkpoint
restart resets the monitor but keeps the chosen limits. The limits are also
saved in the log.

Run `python scripts/test_localisation_health.py` to check this behaviour.
All 11 health tests and 12 integration tests passed against the updated project. The camera-marker integration test was excluded because OpenCV was
missing locally. This change has not had a fresh Webots test yet.

The health monitor also works with the updated two-LiDAR setup. Localisation
uses the primary LiDAR map, while navigation keeps its separate map. A restart
test checks that these maps stay separate. No new Webots run was performed.

## Position and heading uncertainty

The filter now reports how spread out its position and heading estimates are.
This helps show when several possible poses still have significant probability.
The robot still uses the most likely grid pose; this does not change its motion
or replace that pose with an average between possible locations.

The shared pose log includes `localisation_uncertainty`. Calling the filter's
`estimate()` directly gives the same measurements under `uncertainty`:

- `position_std_m`: combined x/y spread in metres, calculated as
  sqrt(var(x) + var(y)). Larger values mean a wider position belief.
- `position_major_std_m`: spread along the direction with the most uncertainty.
- `position_covariance_m2`: the 2 by 2 x/y covariance, including their correlation.
- `heading_resultant`: heading concentration from 0 to 1. Near 1 means headings
  agree; near 0 means there is no clear average direction.
- `heading_circular_std_rad`: heading spread in radians. It handles the angle
  wrap, so -180 and +180 degrees are close. This is null when the resultant is
  at most 1e-12, including a uniform belief or equal opposite headings.
- `resolution_m` and `heading_bin_width_rad`: the grid spacing used for the result.

These values come from the whole belief, including separate possible locations.
They measure uncertainty between grid hypotheses, not the error against the
robot's true position. A single occupied hypothesis gives zero spread, but the
robot can still be wrong or be anywhere within that cell and heading bin.
No extra within-cell uncertainty is added. Map errors are not included either.

The measurements describe the latest predicted/corrected filter belief. Between
filter updates the reported robot pose includes pending encoder motion, but its
uncertainty is not propagated through that pending motion yet. In window mode,
they describe the retained local belief and rely on the existing checks that
prevent significant probability from being discarded when the window moves.

These measurements do not change the estimated pose. The inspection guard below
uses configurable uncertainty limits for pausing and resuming.

Run `python scripts/test_localisation_uncertainty.py`. The seven tests cover
single and separated poses, correlated x/y spread, angle wrapping, ambiguous
headings, moving the tracking window, and logging through the shared pipeline.
No fresh Webots run has been made for this addition.

## Pausing and resuming inspection

Inspection checks localisation before moving or taking a temperature sample.
It pauses if corrections have been missing too long, the first correction has
not arrived, or position/heading uncertainty is too high. Missing or invalid
uncertainty values also block inspection. Mapping/exploration are unchanged.

While paused, the robot requests zero wheel motion and keeps receiving scans.
It records no inspection samples, including readings while driving. Partial
temperature readings are cleared, but completed samples and the map are kept.
A `localisation_paused` event explains the stop and a partial result is saved.

The default uncertainty limits are 0.5 m combined position spread and 0.5 rad
heading spread. They are starting settings, not validated factory safety limits.
Change them in the inspection configuration using `localisation_guard`:

```json
"localisation_guard": {
  "max_position_std_m": 0.5,
  "max_heading_std_rad": 0.5,
  "recovery_timeout_s": 20.0,
  "resume_corrections": 3,
  "resume_stable_s": 1.0,
  "resume_position_tolerance_m": 0.25,
  "resume_heading_tolerance_rad": 0.2
}
```

Time, distance and angle settings must be positive and finite. At least two
corrections are required if `resume_corrections` is changed. The earlier
`localisation_health` settings still control missing-correction limits.

## Recovery and stable resuming

Recovery waits for useful scans while stopped. It does not rotate the robot,
reset its belief, change the map or use the simulator's true pose. It can help
when a temporary obstacle moves away or readings return. It cannot fix every
lost or confidently wrong estimate.

The default resume rule needs three distinct accepted corrections spanning at
least one second. Health and uncertainty must pass, and the estimated poses
must stay within 0.25 m and 0.2 rad of the first pose in that streak. Heading
comparisons handle the -180/+180 degree boundary. The limits describe reported
pose consistency, not a physical movement measurement or accuracy guarantee.

Repeated logs of the same correction do not count. A rejected/empty scan,
invalid pose, failed health check or large pose change resets the streak.
A gap in correction counts starts a new streak rather than assuming the
unobserved intermediate updates were good.

Recovery states in the log are:

- `waiting_for_observations`: no usable stable streak yet.
- `observations_restored`: useful corrections have returned, but more evidence
  or time is needed.
- `ready_to_resume`: the correction count, time and pose-consistency checks pass.
- `failed`: the recovery deadline was reached. This attempt stays stopped even
  if a later scan looks good.

The default recovery deadline is 20 simulation seconds. The complete stable
streak must finish BEFORE it; finishing exactly at the deadline is too late.
Failed scans do not reset the deadline.

When ready, the SAME mission returns to its previous inspecting or returning
phase. Completed samples, visited points, remaining points and the target are
preserved. Old routes and temporary obstacle observations are discarded so the
next step replans using the corrected pose and current scans. Progress checks
restart, but the overall mission timeout is not extended. If it already expired,
the mission ends as incomplete instead. The resume transition still commands
zero motion and takes no sample; movement starts on a later update under the
existing obstacle guard. Sampling must settle again and collect three new readings.

State changes are logged as `localisation_recovery`; automatic continuation also
logs `localisation_resumed`. Final results are still saved after a resumed mission
finishes. A timeout keeps the mission paused with reason
`localisation_recovery_timeout` and return success false. W/S/A/D or Space cancel
it. N/B can start a NEW mission only after the startup health checks pass.

The guard uses the latest grid-belief uncertainty. Pending encoder motion and
map error are not included in that uncertainty, and a confidently wrong belief
can still pass. These checks must be tested in Webots before relying on them
for the final demonstration.

Run `python scripts/test_localisation_resume.py` for ten offline tests covering
stable resuming, duplicate updates, interruptions, pose drift, angle wrap,
mission preservation, timeouts and collecting fresh temperature readings.
The existing guard and recovery tests remain available. Physical pause/resume
behaviour has not yet been verified in a fresh Webots run.

## Failure-scenario tests

Run `python scripts/test_localisation_scenarios.py` to test the filter and
pause/recovery checks together. It uses the real pose pipeline and inspection
guard with synthetic LiDAR scans. The scans come from ray intersections with
rectangles, independently of the filter's distance-field measurement model.

The eight scenarios check:

- An initial error of 0.4 m in both x and y and 20 degrees in heading, using
  a broad initial belief. Three fixed noise seeds each finish within 0.3 m
  and 15 degrees after a scan correction.
- One missing scan is tolerated, and the next good scan clears the streak.
- A longer dropout pauses inspection, then three stable fresh corrections
  resume it without collecting temperature samples during the pause.
- A rejected scan during recovery resets the good-scan streak.
- Repeated artificial 0.4 m obstacle returns are rejected without changing
  the concentrated stationary belief, and eventually pause inspection.
- A timed-out recovery stays paused even when good scans return later.
- Two separated position hypotheses trigger a pause despite a recent correction.
- Equal opposite headings trigger a pause and still produce valid JSON logs.

The ambiguous beliefs are deliberately constructed test inputs, not evidence
that the filter discovers every ambiguous scene. The obstacle case replaces
all wall returns with short returns; it is a stress test, not a simulated cart
trajectory. The dropout scenarios replay a stationary robot's sensors and check
requested commands; they do not simulate braking or actual robot movement.
The incorrect-pose test covers a broad nearby prior, not arbitrary lost-robot
recovery or a confidently wrong initial pose.

These tests passed offline. They do not establish factory accuracy or physical
Webots safety. No production code was changed for this test addition.

## Repeatable localisation benchmark

Run this from the project root, using a new output folder each time:

```text
python scripts/benchmark_localisation.py --output logs/benchmark-development --seeds 3
```

It replays synthetic measurements through the shared `PosePipeline` and compares
its pose with odometry alone. Both methods get the same odometry measurements
and starting pose. LiDAR scans come from the known-map rectangle fixture;
truth is used to generate sensors and calculate errors, not for later pose
updates. The replay uses 100 primary-LiDAR rays and a 0.5 second sampling interval,
not the full 667-ray live controller workload. This is not SLAM, Webots physics,
navigation or a factory test.

The default development run has two routes (a turn and a curve), four synthetic
noise profiles and three seeds: 24 runs. The profiles change travel/turn bias,
encoder noise, LiDAR noise and missing readings. They are benchmark settings,
not the team's calibrated noise levels. Their exact values are saved with the
results. Clean runs are included even when odometry outperforms localisation.
The three clean seeds repeat the same noiseless inputs; they are repeatability
checks, not three independent accuracy observations.

`summary.json` contains each run's position and wrapped-heading RMSE for both
methods, filter setup time, median/p95 pipeline update time, degraded-sample
count, configuration, seeds, source hashes and input hashes. `trajectories.csv`
contains the truth, odometry and estimated poses with per-step errors and timing.
Timing includes the pose-pipeline update, not scan generation, navigation or
rendering. It depends on machine load and does not prove real-time performance.

To plot position and heading errors:

```text
python scripts/plot_localisation_benchmark.py logs/benchmark-development/summary.json --output logs/benchmark-development/errors.png
```

Bars show mean per-run RMSE and error bars show sample standard deviation,
not a confidence interval. Any failed runs are counted in the caption and
excluded from the bars; inspect their records in the JSON separately.

The benchmark reads `config/inspection.json` by default, including map resolution
and filter settings. Use `--config PATH` for a separate candidate configuration;
keep the original settings unchanged while comparing. Fixture map resolutions
of 0.05, 0.1 and 0.2 m are supported. This fixture uses the primary LiDAR model
only; it does not test the added low safety scanner or navigation map.

The output folder must not exist. Failed estimator runs are retained, and the
command exits with a failure status if any run failed. Metrics from a partial
failed run must not be presented as a completed route. Setup failures have null
error metrics, not a fabricated zero error.

For the later tuning check, use a separate zigzag route and new seeds:

```text
python scripts/benchmark_localisation.py --output logs/benchmark-heldout --split heldout --seed-start 100 --seeds 3
```

Keep that noisy evaluation separate from the development runs used to select
settings. A clean zigzag is already used by the benchmark's coordinate-frame
unit test; it is not an unseen geometry test. Input hashes let us check that
baseline and tuned configurations received identical observations.

Run `python scripts/test_localisation_benchmark.py` to check reproducible inputs,
clean odometry, route clearance, failure reporting and a nonzero starting heading.
No production filter or controller settings were changed for this benchmark.

### Recorded baseline

The first development baseline completed all 24 runs at 0.1 m resolution.
The table shows mean per-run position RMSE across both routes and three seeds.
Clean repetitions use identical noiseless inputs. No settings were tuned.

| Synthetic profile | Odometry RMSE (m) | Localisation RMSE (m) |
| --- | ---: | ---: |
| clean | 0.0000 | 0.0846 |
| low | 0.0316 | 0.0837 |
| medium | 0.1123 | 0.0944 |
| high | 0.2073 | 0.0990 |

The baseline is in `results/localisation/baseline/`, including per-step data
and `errors.png`. Localisation does not beat clean or low-noise odometry
on average here. Keep this limitation visible when comparing later tuning.
Wall times are indicative: this desktop also ran short verification tasks
during part of the batch, so they are not isolated CPU benchmarks.

## Current status

The filter, shared-controller health reporting, uncertainty checks, inspection
pause, stopped recovery and stable resume are implemented. The combined offline
check on 26 November 2026 passed 83 tests and skipped one camera-related test
because OpenCV was not installed. No tests failed and source syntax checks passed.
See [localisation_checks.md](localisation_checks.md) for the saved evidence,
repeat command and remaining live checks. These additions have not had a fresh
integrated Webots run. Completing the code does not establish factory readiness.

### Earlier component results

Five synthetic known-map trials produced position RMSE of 0.062-0.069 m,
compared with 0.083-0.125 m for biased odometry alone. These are small component
tests, not factory or SLAM results. The route is aligned with heading bins, so
near-zero synthetic heading error must not be presented as general accuracy.

The Webots R2025a known-map component test passed on 16 November 2026:
79 timestamp-matched estimates, zero unmatched estimates, zero elevated-contact
steps and 2.462 m maximum displacement from the start. Position RMSE was
0.0702 m; clean encoder odometry alone achieved 0.0119 m. Thus this run verifies
the live sensor/controller path, not an improvement over clean odometry.
The 0.2 m grid quantises the reported pose. Full-factory performance and the
frozen-SLAM-map handoff were outside this 16 November test. Later handoff and
autonomy tests are reported in the integration/autonomy guides. Initial PROTO download failures
were resolved by granting network access. Webots also emitted clipboard,
window-geometry and OpenGL warnings; visual appearance was not verified.
That earlier standalone test predates the shared-controller reliability changes.

## Run locally

From the project root, using a Python interpreter with NumPy:

```powershell
python -m pip install -r requirements.txt
python scripts/test_localisation.py
python scripts/evaluate_localisation.py
python scripts/configure_localisation_python.py
```

On Ahmed's computer the tested interpreter is `C:\Users\Ahmed\anaconda3\python.exe`.
The configuration script writes ignored, machine-specific runtime.ini files for
the two new controllers only. Then open `worlds/localisation_test.wbt` in Webots.
This separate known-map test automatically drives an L-shaped route and stops.
Its supervisor records ground truth independently and sends nothing to the robot.
Results should appear in `logs/localisation_webots_summary.json`. The evaluator
quits Webots after 34 simulated seconds. Do not use this test configuration on
the factory: its map and starting pose belong only to the small test scene.

## Interface for Azzam

Export the frozen SLAM occupancy map as JSON:

```json
{
  "schema_version": 1,
  "frame": "map",
  "resolution_m": 0.2,
  "origin_xy_m": [0.0, 0.0],
  "origin_yaw_rad": 0.0,
  "row_order": "bottom_to_top",
  "data": [[1, 1, 1], [1, 0, 1], [1, 1, 1]]
}
```

Rows increase with map y; columns increase with x. Origin is the bottom-left
cell corner. Values are probabilities 0..1, or -1 for unknown. Convert integer
0..100 occupancy values before export. Free <=0.35, occupied >=0.65.
Rotated map origins must be resampled. Provide the final estimated robot pose
and its uncertainty in this same frame. Do not substitute factory geometry or
simulator pose for the learned map or SLAM handoff.

```python
from localisation import GridMap, GridMarkov, relative_motion
filter = GridMarkov(GridMap.load("maps/frozen_slam.json"))
filter.initialise(slam_pose, position_sigma_m=0.35, heading_sigma_rad=0.25)
filter.predict(*relative_motion(previous_odometry, current_odometry))
filter.correct(ranges, ray_angles, min_range, max_range, sensor_pose=(0, 0, 0))
pose = filter.estimate()
```

Odometry poses can remain in Letian's initial-robot frame: relative_motion
converts consecutive poses to a previous-body-frame displacement. The filter
itself stays in the map frame. Ray angles are CCW from sensor forward +x;
sensor_pose is the planar sensor mount relative to the robot.

The standalone `grid_localisation` controller uses native LiDAR point-cloud
coordinates to obtain ray angles. It retains wheel geometry and device names
from Letian's controller, but is a separate implementation. It logs estimates
and supports manual driving when known_map_test_only is false. The team factory
already uses the filter through PosePipeline in robot_interface, which remains
the single wheel-command owner. The standalone scene does not exercise the
shared inspection pause/recovery path.

## Replay existing recordings

```powershell
python scripts/replay_localisation.py --log data/samples/RECORDING.jsonl --map maps/frozen_slam.json --output logs/replay.jsonl --initial-pose X Y YAW --angle-convention bin-centres
```

The map must correspond to the recorded environment. The initial pose refers
to the first recorded sample. Old sample logs are from Letian's small room,
not the factory. Legacy logs lack exact ray angles: explicitly choose and
validate bin-centres or endpoints against a known wall. Replay refuses to
overwrite an existing output. Invalid/null/max-range readings are ignored.

## Algorithm and limitations

Belief is a normalised dense grid over x, y and heading. Prediction distributes
motion between neighbouring cells and heading bins, adds separable Gaussian
uncertainty and removes occupied/unknown pose cells. Heading wraps; spatial
boundaries do not. Correction uses a hit/random mixture and an eight-neighbour
obstacle-distance field, accumulating weights in log space. The output is the
highest-probability pose, plus peak probability and entropy. A multimodal
belief can remain ambiguous; the reported pose is not a guarantee of safety.

The endpoint likelihood model does not ray-trace occlusion. The distance field
is a chamfer approximation. Spatial/angular resolution limits accuracy, and
frequent fractional motion updates can introduce numerical diffusion. Sensor
updates are gated by motion to avoid repeatedly counting stationary scans.
No kidnapped-robot recovery, navigation or SLAM is claimed. Global uniform
initialisation exists but is not validated on the full factory.

Dense filtering is expensive on the 112 x 56 m factory. A two-million-state
guard rejects oversized configurations. Agree a suitable cropped map or
coarser resolution before full integration; do not silently drop map regions.
Unknown space is excluded from robot hypotheses. Deliberate sensor noise is
currently exercised in synthetic tests, not added to the team's factory.

When uploading changes through GitHub, preserve the repository folder paths
and review shared-controller changes against the latest team branch.

## Parameter tuning

I compared two settings against the existing benchmark: a narrower sensor
sigma (0.12 m), and the same sigma with 16 beams instead of 24. Each candidate
used the turn and curve routes with clean and high noise, seed 0. All eight
candidate runs completed and their sensor input hashes matched the baseline.

| Setting | Mean position RMSE | Mean of median update times |
| --- | --- | --- |
| Existing settings | 0.0950 m | 190.4 ms |
| Sigma 0.12 m | 0.0954 m | 188.5 ms |
| Sigma 0.12 m, 16 beams | 0.1004 m | 132.4 ms |

The narrower sigma did not improve position accuracy. Fewer beams were faster,
but increased position error and failed the high-noise heading limit. I kept
the existing settings. Neither candidate passed screening, so the separate
held-out runs were not started. This is a small synthetic comparison, not
proof that the current settings are optimal or a new Webots validation.
Timing is indicative because the baseline was recorded in an earlier batch.

The acceptance rules were saved before running the candidates. They require
a useful accuracy or speed improvement without exceeding the error limits.
The protocol, individual results and trajectories are in
`results/localisation/tuning/`. Six tests check the comparison rules, including
rejecting failed runs, different inputs and accuracy regressions.

To repeat the study, use a new output directory:

```powershell
python scripts/tune_localisation.py --output logs/tuning-repeat
python scripts/test_localisation_tuning.py
```

This script never changes the production configuration. Any future selected
candidate still needs checking in Webots with the team's integrated controller.
