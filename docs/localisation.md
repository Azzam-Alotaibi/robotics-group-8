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
pose accuracy or a calibrated safety score. This change does not pause driving,
change sampling or implement recovery.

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
localisation as `degraded`. It does not stop the robot yet.

The log shows one of three states:

- `awaiting_correction`: waiting for the first accepted LiDAR correction.
- `tracking`: a correction has been accepted and no limit has been reached.
- `degraded`: at least one limit has been reached. `reasons` explains which one.

`tracking` does not guarantee that the estimated position is right. These
checks only tell us whether corrections are still being accepted.

The starting limits are 3 seconds, 0.75 metres, or 6 uncorrected scans in a row.
They still need testing in Webots before we use them to decide when to stop.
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
not mean recovery has been confirmed. Checking several good scans before
resuming movement will be added separately. A new map handoff or checkpoint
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

This change only adds measurements. It does not set uncertainty thresholds,
stop the robot or decide when it is safe to resume.

Run `python scripts/test_localisation_uncertainty.py`. The seven tests cover
single and separated poses, correlated x/y spread, angle wrapping, ambiguous
headings, moving the tracking window, and logging through the shared pipeline.
No fresh Webots run has been made for this addition.

## Pausing inspection when localisation is unreliable

Inspection now checks localisation before moving or recording a temperature
sample. It pauses if corrections are missing for too long, the filter is still
waiting for its first correction, or the position/heading belief is too broad.
Missing or non-finite uncertainty values also block inspection.

The mission enters `paused_localisation` and requests zero wheel motion. The
filter keeps receiving scans. No inspection updates run while paused, so no
stopped or en-route temperature samples are added. Partial temperature readings
are cleared so readings from before the pause cannot confirm a new hotspot.
Completed samples and the map are kept. A `localisation_paused` event records
why it stopped, and a partial mission result is saved with return success false.

This version stays paused even if the next scans look better. Bounded stopped observation recovery is described below. Automatic
resuming is not included yet. W/S/A/D or Space cancel the paused mission;
manual driving still uses the existing obstacle guard. Once tracking is good,
pressing N or B starts a NEW mission, not a continuation of the paused one.
An unsuccessful restart leaves the old mission paused. Starting inspection is
also refused while localisation is unreliable. Mapping/exploration are unchanged.

The default uncertainty limits are 0.5 m combined position spread and 0.5 rad
heading spread. Reaching either limit pauses inspection. These are starting
settings that still need live testing, not measured factory safety guarantees.
They can be changed with this entry in the inspection configuration:

```json
"localisation_guard": {
  "max_position_std_m": 0.5,
  "max_heading_std_rad": 0.5
}
```

Both values must be finite and positive. The earlier `localisation_health`
settings still control missing-correction time, distance and scan limits.
The guard uses the latest grid-belief uncertainty; it does not yet propagate
uncertainty through pending encoder motion. It also cannot detect every
confidently wrong estimate.

Run `python scripts/test_localisation_guard.py`. Seven offline tests check
pausing, rejected starts, clearing partial readings, keeping maps/samples,
latched pauses, valid command forwarding and invalid settings. The controller
also passes Python syntax compilation. A fresh Webots test is still needed to
check physical stopping, false pauses and manual restart before relying on it
for the final demonstration.

## Recovery while stopped

When inspection pauses, the robot now waits for useful scans for a limited
time. The filter keeps its normal scan update rate. This does not rotate the
robot, reset its belief, change the map or use the simulator's true pose.
It can help when a temporary obstacle moves away or useful LiDAR readings
return. It is not a solution for every wrong pose or lost-localisation case.

Recovery is logged as one of these states:

- `waiting_for_observations`: no fresh, usable correction yet.
- `observations_restored`: a correction after the pause has been accepted,
  and the health and uncertainty checks currently pass.
- `failed`: the recovery deadline was reached without restoring observations.

The default deadline is 20 simulation seconds. Set `recovery_timeout_s` in the
existing `localisation_guard` configuration to change it. It must be finite
and positive. This is a starting value that still needs Webots validation.
A first correction arriving exactly at the deadline is too late. Repeated
failed scans do not restart the timer, and a timed-out attempt stays failed.
If observations return and are then lost again, the original deadline applies.

An increasing accepted-correction count AND a correction timestamp after the
pause are required. Re-reading an old log status cannot count as recovery.
The robot stays paused in all three states and records no inspection samples.
One good correction does not yet authorise movement. Requiring several stable
updates and resuming the previous mission will be the next change.

State changes produce `localisation_recovery` events. Partial mission results
also include the recovery state, elapsed time and timeout. On failure the
mission reason is `localisation_recovery_timeout`, with return success false.
The paused mission still needs manual cancellation or an explicit new N/B
mission after the startup checks pass.

Run `python scripts/test_localisation_recovery.py`. Seven offline tests check
freshness, exact timeouts, invalid time/settings, renewed observation loss,
and that inspection stays stopped after recovery or failure. The controller
passes Python syntax compilation. Physical stopping and recovery in Webots
have not been verified for this change yet.

## Current status

The fixed-map histogram filter, sensor-log replay and synthetic evaluation are implemented.
Nine automated tests pass on Python 3.11.5 / NumPy 1.24.3.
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
Existing controllers, scenes and teammates' assets are unchanged.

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
and supports manual driving when known_map_test_only is false. For final team
integration import the filter into the shared controller and keep one wheel
command owner. Avoid running two controllers against the same robot devices.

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

This directory was downloaded as ZIP. It has no Git history or configured
remote. No commits or pushes were made. Use a proper checkout of Ahmed's branch
before publishing, and preserve the original contributors' history.
