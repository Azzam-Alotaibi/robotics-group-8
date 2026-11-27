# Localisation checks and handoff

The localisation changes are implemented and checked offline. The new pause
and resume behaviour still needs a run in the shared Webots controller.

## Saved checks

On 26 November 2026, the combined check ran 84 tests: 83 passed, one was skipped,
and none failed. The skipped Windows marker-argument test imports camera code
that needs OpenCV, which was missing from the local interpreter. Syntax checks
also passed. The report and hashes of the checked Python files are saved in
`results/localisation/validation/offline.json`.

The checks cover the filter, handoff, primary/navigation map separation, health
counters, uncertainty, stopping, recovery deadlines, stable resuming, sampling,
failure scenarios, benchmark inputs and tuning decisions. They run the actual
pipeline and mission components offline, not the Webots robot controller loop.

From the project root, with the project dependencies installed:

```powershell
python scripts/validate_localisation.py --output logs/localisation-check.json
```

Choose a new output filename each time. The command exits unsuccessfully if a
test fails or a checked source file has a syntax error. Skips are listed
separately; a successful exit with skips is not a full dependency check.
Rerun after installing the project requirements to include the camera check.

The saved benchmark contains 24 synthetic baseline runs. Eight further tuning
runs tested two alternatives; neither passed the declared screening rules, so
the production settings were kept. No held-out tuning runs were needed after
that rejection. These results use an ideal known map and are not factory scores.

## What the shared controller does

After the SLAM map is frozen, PosePipeline estimates pose using the primary
LiDAR map. Navigation retains its separate map and low safety scanner.
LocalisationGuard checks health and uncertainty before inspection can move or
sample. Pausing keeps the completed samples and map but clears partial readings.
The final motor-command check requests zero wheel speed while paused.

Stopped recovery waits for three distinct accepted corrections spanning at least
one second, with consistent poses and passing health/uncertainty checks. It
resumes the same mission, replans and requires fresh settled readings. A timeout
keeps the mission stopped. It does not recover arbitrary lost poses, rotate to
search, or use ground truth to correct the estimate.

## Remaining Webots checks

Use the latest shared branch with dependencies installed in the Python
interpreter Webots uses. Start with `worlds/inspection_demo.wbt`, which assigns
`robot_interface` and includes both scanners. The older `localisation_test.wbt`
uses a separate controller and cannot validate these reliability changes.

1. Map the room with W/S/A/D, then press H to stop and freeze the learned map.
   Check that handoff succeeds and localisation receives accepted corrections.
2. Press N or B to start inspection. Confirm normal movement, sampling and
   the health/uncertainty fields in the JSONL pose records.
3. In a controlled sensor-failure test, interrupt useful primary LiDAR updates
   long enough to trigger the guard. Check actual stopping, not only the logged
   command, and confirm no new temperature samples are recorded while paused.
4. Restore useful scans before the recovery deadline. Check three fresh stable
   corrections, the `localisation_resumed` event, preserved completed samples,
   replanning and fresh readings after settling. Repeated logs must not count
   as new corrections.
5. Repeat with failure lasting beyond 20 simulation seconds. Confirm the
   mission stays paused even when good scans return. Check manual cancellation
   and that any new mission still passes the startup checks.
6. Complete a mission after a resume. Check its final result is saved and its
   completion/return status matches what actually happened.

The controlled sensor interruption needs a test-only setup; it has not been
added to production controls. Keep the safety scanner active. A nearby object
does not reliably force localisation failure because beam skipping may reject it.

Save the world/configuration, source revision, JSONL log and inspection result
for each live test, with a clear pass/fail note. Measure pause/resume behaviour
and position error separately. Full-factory accuracy, confidently wrong poses,
and mission completion remain unverified by this offline report.

Before merging, compare shared files with the current main branch, especially
`robot_interface.py`, `pose_pipeline.py` and `inspection.py`. This report covers
the local source hashes saved with it, not later teammate commits.


## Compatibility review, 27 November 2026

Compared the new localisation-branch and main ZIP snapshots. The branch contains
all prepared localisation Python changes. Main adds bounded pose correction,
planned-turn handling and refuge recovery. The combined source retains those
changes along with localisation health, uncertainty and stopping.

Inspection now pauses when the pose-correction guard is withholding or rejecting
a pose. Those updates cannot build a stable resume streak. Resuming resets the
new encoder/refuge stall timers so time spent paused does not trigger a stale
navigation recovery. Mapping and the correction guard's bounds remain unchanged.

The combined source passed 83 localisation/shared-pipeline tests (one camera
check skipped) and 52 further navigation/compatibility tests. The autonomy test
module could not import because OpenCV is missing. This is not a full autonomy
pass or a fresh Webots test. See combined.json and navigation-combined.json in
results/localisation/validation. Earlier reports describe earlier source hashes.

Run the new interaction tests with:

```powershell
python scripts/test_localisation_combined.py
```

The repository-root localisation.md is an older accidental duplicate. Keep the
current documentation in docs/localisation.md and remove only the root copy.
