# Inspection control and localisation audit

Closed-loop acceptance is still being evaluated. Component checks alone do not
establish completion of dynamic avoidance or the whole-factory mission.

## Component verification

All **92 tests passed**: 69 autonomy, 13 integration and 10 localisation.
The factory-preservation check passed with 786 collision shapes and the
existing device/geometry contract. Exact output is retained in
[`component-checks.txt`](component-checks.txt), with run metadata in
[`component-checks.json`](component-checks.json).

## Problems addressed

- Circular inflation rejected passages the actual Pioneer collision body could
  traverse. The bounded local pose search now uses the same padded body as the
  inspection braking guard, including swept translations and turns.
- Independent recovery motions overrode committed local routes. Inspection now
  owns its motion requests, with the braking guard retaining final authority.
- Histogram cell jumps made a short manoeuvre chase a past waypoint. Local
  tracking uses continuous relative encoder motion. Large disagreement with
  localisation invalidates the route rather than ignoring the correction.
- Searches exhausted their budget against a wall while the door lay away from
  the goal. Known-free, obstacle-aware distances guide the bounded pose search.
  Centreline guides do not authorise motion through unknown or blocked cells.
- A correction could place the padded body inside an existing occupied margin.
  Escape may only reduce that overlap, cannot introduce a new one, and cannot
  exempt unknown cells. The frozen occupancy map is never edited to create space.
- Rejected static prefixes, idle steps and candidate switches could repeatedly
  reset waiting/progress state. Rejected commands now retain their blocking
  context, and blocked candidates have bounded deferral between actual samples.
- A local route could finish outside the sampling arrival radius. Its endpoint
  tolerance now accounts for the follower's additional 45 mm tolerance.
- A snapped entrance cell centre could declare return before reaching the
  continuous map origin. Return now retains the exact entrance coordinate,
  including final steering, and uses a 0.12 m estimated arrival tolerance.
  Physical return error is still independently evaluated at 0.35 m.
- Switching between local goal distance and global route length could time out
  a moving robot. Encoder translation and increasing turn extent now preserve
  progress across route modes; repeated turn oscillations do not extend it.
- A static regression exposed one rear-corner contact with a partition outside
  the forward lidar view. All sixteen existing Pioneer sonar sensors now
  supplement inspection obstacle observations and the braking sweep. Rear
  escape permission is rechecked during execution. Sonar is not fed into lidar
  SLAM or the histogram lidar measurement model.
- Moving-cart returns accumulated false fixed-wall evidence in localisation.
  Optional consensus beam skipping rejects inconsistent observations only when
  the tracking prior is concentrated. Sparse inconsistent scans retain the
  predicted belief and report `sensor_mismatch`; broad initial beliefs still
  use all observations.
- Route compression merged curved primitives into straight waypoints, allowing
  the follower to request a blocked turn instead of following the curve. Arc
  nodes now retain their type and use bounded pure-pursuit steering. A recorded
  obstacle-point regression fails at 40 s on commit `09f22de` (0.455 m remaining)
  and reaches the 0.12 m goal tolerance in 30.7 s after the fix. This replay is
  distinct from a physical closed-loop acceptance run.
- A clearance-only turn for the first blocked goal prevented consideration of
  reachable staging routes. All staging routes are now checked before requesting
  that fallback. A regression checks that a reachable alternative wins.

The Pioneer envelope is derived from the [official R2025a collision model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/adept/pioneer3/protos/Pioneer3dx.proto).
Sonar mounts and calibration follow that model and the [official distance sensor](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/adept/pioneer3/protos/Pioneer3DistanceSensor.proto).
No simulator pose, actor route, floor layout coordinates or hotspot truth is
an input to navigation or localisation.

## Estimator replay

Replaying the recorded motions and scans of the failed layout-1 adaptive cart
run reduced position RMSE from **0.4560 m to 0.1127 m** with consensus beam
skipping. The recording contains 6,977 samples. This evaluates the estimator
under an already recorded trajectory; it is not a closed-loop navigation result.
The predicted commands were not regenerated during that replay.

## Acceptance criteria and provenance

A compact mission is accepted here only if it finishes every retained candidate,
returns within the unchanged 0.35 m physical tolerance, and has zero recorded
mapping plus inspection contacts. A completed run with contacts is retained as
a failure of this acceptance criterion. Ground truth is used by the observer
for evaluation and paired physical checkpoint restoration only.

Final-source trials and their complete raw outcomes will be linked here after
the running acceptance checks finish. Intermediate and interrupted trials must
remain distinguished from final-source results. Source/runtime manifests record
the implementation used by each trial; they are not interchangeable.

Map-resolution comparisons retain the physical scene, actor route, robot speed
and noise settings. A finer map can change candidate count and exploration
history. These trials must not be pooled with 0.2 m trials as identical tasks.
The delivered configurations still use a 0.2 m map; the runner now exposes an
explicit `--map-resolution` option for reproducible comparisons.

## Whole-factory observation and remaining scope

The separate factory audit reached **1,200 simulated seconds**, travelling
218.5 m with zero recorded contacts. It observed RCV and RTN door markers, did
not establish entry into a marked room, and remained in mapping. Mapping
position RMSE was 1.0802 m. Its frozen source predates the final inspection
changes in this audit. This is partial coverage evidence, not a completed
factory mapping, inspection, temperature survey or return mission.

The full three-layout/five-seed paired evaluation and end-to-end whole-factory
acceptance are not complete. Hotspot recall remains a separate metric from
navigation completion. Coarse candidate spacing can miss a true hotspot, so
successful return cannot by itself support a detection-efficiency claim.
