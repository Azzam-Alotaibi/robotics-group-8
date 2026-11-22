# Inspection control and localisation audit

The final runtime passed **16 of 16 compact Webots inspection missions**:
all retained samples completed, independent physical return below 0.35 m, and
zero recorded mapping/inspection contacts. These use eight paired mapping
checkpoints, not sixteen independent mapping runs. Whole-factory acceptance
and the full research evaluation remain incomplete.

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

### Final runtime results

| Suite | Layouts / seed | Spacing | Accepted policy runs | Samples per policy | Maximum physical return error | Contacts |
| --- | --- | --- | ---: | --- | ---: | ---: |
| [Static](route_priority_static/results.json) | 0, 1, 2 / 0 | 1.2 m | 6 / 6 | 7, 4, 5 | 0.1160 m | 0 |
| [Central moving cart](route_priority_cart/results.json) | 1, 0, 2 / 0 | 1.2 m | 6 / 6 | 4, 7, 5 | 0.1868 m | 0 |
| [Dense moving cart](route_priority_dense/results.json) | 0, 2 / 1 | 0.8 m | 4 / 4 | 17, 10 | 0.3000 m | 0 |

Each pair uses identical candidate cells and the same saved physical mapping
checkpoint for uniform and adaptive inspection. The final configuration uses
low sensor noise, a 0.25 m/s inspection speed limit, and 0.2 m map resolution.
Dynamic trials keep the cart's central y = -1.5 m lane; observed cart patrol
and drive tracking passed for every final dynamic run. Its motion was not
inferred merely from issued commands. The physical return threshold was not
relaxed. Actual controller completion times, including long waits and detours,
remain in the raw outcomes and CSV exports.

[`trace-verification.json`](trace-verification.json) independently recomputes
the physical return errors and contact totals from the retained truth traces.
Run `python scripts/verify_control_audit.py` to reproduce that consistency
check. All sixteen records have `accepted: true`, with 118 completed sample
locations in total. Each final suite also includes `summary.json`, `results.csv`,
`results.png`, the learned maps, sensor metadata, truth and estimate traces.

[`trial-index.json`](trial-index.json) compares normalised runtime files and
inspection configurations with each frozen source snapshot. Only the three
`route_priority_*` suites match the final runtime and configuration. The index
retains 52 trial directories, and [`outcomes.csv`](outcomes.csv) retains 190
reported policy outcomes across intermediate and final versions. Interrupted
trials and partial inspection records are explicitly labelled. Older accepted
runs are not pooled with the sixteen final-runtime results; older failures,
including a rear-corner contact and return timeouts, remain visible. Manifest
hashes identify earlier experimental snapshots; they do not make their code
interchangeable with the delivered version.

Map-resolution comparisons retain the physical scene, actor route, robot speed
and noise settings. A finer map can change candidate count and exploration
history. These trials must not be pooled with 0.2 m trials as identical tasks.
The delivered configurations still use a 0.2 m map; the runner now exposes an
explicit `--map-resolution` option for reproducible comparisons.

## Reproduction

Use the Python environment containing `requirements.txt` dependencies. The
following commands start isolated Webots projects and freeze their source once
per suite. Each output directory must be new. Replace the Webots executable path
for another installation. The dynamic commands retain the central cart lane
at y = -1.5 m, low sensor noise and the 0.2 m production map resolution.

```powershell
python scripts/test_autonomy.py
python scripts/test_integration.py
python scripts/test_localisation.py
python scripts/validate_factory_integration.py
python scripts/run_inspection_experiments.py --webots D:/Webots/msys64/mingw64/bin/webots.exe --output ../audit-static --layouts 0 1 2 --seeds 1 --noise low --limit 900 --wall-timeout 1200 --speed .25 --spacing 1.2 --port 1528
python scripts/run_inspection_experiments.py --webots D:/Webots/msys64/mingw64/bin/webots.exe --output ../audit-cart --layouts 1 0 2 --seeds 1 --dynamic --noise low --limit 900 --wall-timeout 1800 --speed .25 --spacing 1.2 --port 1526
python scripts/run_inspection_experiments.py --webots D:/Webots/msys64/mingw64/bin/webots.exe --output ../audit-dense --layouts 0 2 --seeds 1 --seed-start 1 --dynamic --noise low --limit 1200 --wall-timeout 1800 --speed .25 --spacing .8 --port 1530
python scripts/report_inspection_experiments.py ../audit-static/results.json
```

The report tool retains failed outcomes. The compact fixture is an integration
stress test; its candidate spacing and limited seed counts do not replace the
proposal's full research evaluation.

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

## Teammate temperature branch check

The unmerged `kaiyu/temperature-map` branch at `6858d2a` was extracted into an
isolated review directory. Its temperature-map test script completed with zero
failures; the output and exact revision are in
[`temperature-branch-check.json`](temperature-branch-check.json). It was not
merged into the controller under closed-loop acceptance here.

Its existing `tools/temperature_from_runs.py` was also run unchanged on the six
final static missions and four dense dynamic missions. The inputs contain the
actual inspection samples. Results are retained in
[`temperature-offline.csv`](temperature-offline.csv) and
[`temperature-offline-plots/`](temperature-offline-plots/).

On these recordings, the 1.2 m runs found 2 of 12 whole-field hot regions by the
inspection rule and 1 of 12 by the fitted map, with one map false positive.
Both methods found 6 of 8 in the 0.8 m runs. Interpolation alone did not recover
the missed coverage. The teammate evaluator uses whole-field regions and its
own matching tolerances; these figures must not replace the main runner's
accessible-region recall or be pooled as identical metrics. These are offline
diagnostics, not a closed-loop refinement or strategy-efficiency result.

The teammate's snapping/refinement study uses known fixture walls. Transferring
those methods to the learned map, preserving identical candidates for both
policies, and evaluating any additional measurements still requires integration
and physical testing. No such benefit is claimed from this audit.
