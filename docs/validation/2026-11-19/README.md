# Webots validation, 19 November 2026

Historical results for runtime at `c12ac51`. A later
[recovery follow-up](../2026-11-19-recovery/README.md) found that the older
stable-cart fixture scarcely moved because of floor friction. Treat its runs
as inserted stationary-obstacle cases, not verified moving-cart avoidance.
The follow-up preserves that audit and tests an actor whose motion is measured.

This is measured prototype evidence, not acceptance of autonomous whole-factory inspection.
The integration is based on team main `39eed30`; the source hashes and original
runner snapshots are retained beside each experiment table. Webots R2025a,
Python 3.13, NumPy 2.5.5, SciPy 1.18.1 and OpenCV 5.1 were used on Windows.

## Results

| Check | Measured outcome |
| --- | --- |
| Component/integration/localisation tests | 43 passed |
| Perception and evaluation pipeline regressions | Both scripts reported 0 failures |
| Factory geometry contract | 786 collision shapes; original geometry/device contract preserved |
| Static, 3 layouts x 5 paired seeds | 30 policy runs: 21 complete, 3 incomplete, 2 refused, 4 skipped after 2 mapping failures |
| Static independently verified returns | 21/30 |
| Static completed runs without mapping/inspection contacts | 19/30 |
| Corrected physical corridor cart | {'incomplete': 2}; 0/2 verified returns; 0 yielding simulation steps |
| Earlier tall cart / low-obstacle stress | {'incomplete': 2}; 0/2 contact-free completed runs |
| Full factory run | not_finished; 3305.9 simulated seconds; 0 contact events |
| Full factory mapping position RMSE | 7.08 m; significant drift, unsuitable for accepted inspection |
| Specialist ArUco factory door scans | 11/11 doors at each of 0.5 and 1.0 rad/s, 0 wrong rooms, all 22 markers mapped |

The ArUco test restores the robot at each door using the evaluation supervisor.
Its approximately 1.5 cm maximum marker map error is **not** autonomous SLAM or
localisation accuracy. It does not show that navigation reached those doors.

## Evidence and limits

`static/results.csv` includes all planned policies, failed mapping and incomplete
navigation. `failures.json` identifies the unsuccessful cases. Both policies
share a learned map, initial state and candidate set; they reorder those same
points. Recall can remain below 100% after visiting every candidate. The figures
use estimated travelled distance, and the CSV reports independent physical
return error and separate mapping/inspection position RMSE.

Contact accounting includes mapping plus inspection. A contact already present
at the mapping checkpoint remains counted when a restarted inspection begins;
it is not discarded as startup noise. Low shelf boards below the LiDAR plane
are a known missed-obstacle case. Route completion does not imply safe coverage.

The full 15-pair static snapshot used XY/yaw restoration at the nominal spawn
height. The later `body_transform_restart` rerun preserves the complete settled
body transform. It still records the shelf contact; it is not presented as a
safety fix. The shipped runner uses the improved restoration. Per-case source
hashes and runner snapshots distinguish these harness versions.

The corrected dynamic snapshot removes the cart body during mapping, then adds
it to the inspection corridor at y=-1.5 m. Its physical cart moves at 0.15 m/s
and yields within 0.75 m to a robot ahead. This is a reciprocal-yield experiment;
it does not certify arbitrary moving-obstacle avoidance. Earlier runs with a
parked cart in the mapping world are superseded and excluded from this table.
The earlier 0.35 m wide, 0.8 m tall cart dropped to about 0.17 m centre height
during its contact case, consistent with tipping below the LiDAR plane. That
failure is retained separately under `tipped_cart_stress`, not silently removed.
The corrected cart is 0.45 m wide with a low centre of mass; its sensor-visible
geometry is an explicit scenario assumption, not a fix for low-obstacle blindness.
Both corrected-cart policies stopped with `path_blocked` after 5 of 7 samples.
No contact was recorded, but neither mission completed. This is a failed
dynamic mission with a conservative stop, not a passed moving-obstacle mission.

`factory.json` records the latest isolated factory run and its termination.
The robot travelled approximately 193 m and observed W01-W04 door markers,
but recorded no confirmed room-entry transitions. Mapping position RMSE reached
7.08 m. This drift is a major unresolved failure; zero recorded contacts does
not make the large-scene mapping result acceptable.
The validation requested a 3,600 s simulation limit and a 900 s wall-time limit,
below the 14,400 s controller budget. The launcher exceeded the wall-time limit;
the verified test window was then closed gracefully. The final logged simulation
time and termination record are preserved. Unresolved frontiers, a validation cutoff, or trajectory bounds must not
be reported as complete floor coverage. Whole-factory exploration, low-obstacle
perception and recovery from blocked routes remain unaccepted.

## Reproduce

Follow [the autonomy guide](../../autonomy.md). Use `provenance/runner_snapshot.py.txt`
when reproducing the exact historical harness instead of the latest runner.
Runtime/source manifests identify the code snapshot. Raw simulation logs remain
in the local validation workspace; enriched results are in the delivered
evidence folder, outside Git.
The original manifests hash raw Windows bytes. The additional canonical runtime
manifest normalises CRLF to LF for comparison after Git line-ending conversion.
Original raw JSON is preserved; `evaluated_results.json` records the current
offline report hash and repairs old inspection-only collision accounting from
retained mapping truth logs. Missing evidence stays null.
