# Mapping and navigation regression investigation

Base: main `1f303d4`, including the team's sampling integration. The incoming
report describes Linux failures in two formal experiment groups. Those original
recordings were not supplied. Exact reproduction of their map, collision counts
and the 143 s doorway stop is therefore not claimed.

## Confirmed findings and changes

1. **Raster-sensitive passages.** A conservative 0.2 m occupancy map can close
   a marginal channel after centimetres of endpoint spread. The deterministic
   doorway test varies grid phase through ten offsets: the coarse map loses
   routes while the 0.1 m map retains them. No wall cell is removed, unknown
   space is not filled, and the 0.32 m planning radius is unchanged. The compact
   inspection configuration now defaults to 0.1 m. The factory retains its
   separate 0.2 m configuration; full-factory scalability is not certified here.
   Fresh Windows layout-2/seed-0 runs completed with both resolutions, so these
   alone do not reproduce the reported Linux `disconnected_frontiers` failure.
   A separate baseline layout-2/seed-4 run did fail with
   `disconnected_frontiers` at 37.664 s. Its saved 0.2 m map is reproduced
   exactly from the retained recording. Re-rasterising that same SLAM state at
   0.1 m restores an inflated route. See [the diagnosis](recorded-map-diagnosis.json)
   and [the comparison figure](same-recording-doorway.png).
2. **Entrance refusal diagnostics.** The refusal gate remains conservative.
   Logs now distinguish a raw known-free connection from an inflated route and
   retain start/entrance cells, resolution, radius and progress information.
   A raw centreline is never treated as an executable body path. The reported
   layout-2/seed-4 frozen map remains unavailable for direct offline diagnosis;
   our local seed-4 raster failure is separate evidence.
3. **Exploration progress.** Mapping navigation previously relied on route
   length despite map refreshes and pose corrections. It now observes encoder
   movement independently of those changes. Local route resets also no longer
   restart the allowance for repeating the same turn oscillation. This fixes
   reproducible progress-accounting defects; it does not establish the cause of
   every reported `unresolved_frontiers` outcome.
   The central-scan intermediate version reproduced `unresolved_frontiers` in
   layout 2/seed 0: both raw and inflated geometric routes still existed, but
   the drive guard rejected the proposed turn. The old exploration controller
   kept retrying the same heading until it blacklisted the frontier. Mapping
   now requests the same observed, known-space footprint route used during
   inspection when the drive guard blocks execution, retaining committed
   encoder-tracked manoeuvres across map refreshes. Reverse motion still
   requires observed rear clearance or a recent encoder trail. The saved
   [body-route diagnosis](body-route-diagnosis.json) contains a feasible turn
   and arc using the recorded map and sensor observations, without ground
   truth. The first physical rerun completed mapping in 119.776 s of explorer
   time with no failed frontiers and 860 body-route control steps.
4. **Shelf contact reproduced.** On the baseline layout-0/seed-4 run, contact
   first occurred at 55.36 s near world (-2.03, 1.48), at z = 0.239–0.246 m.
   These coordinates intersect the front edge of the lowest shelf board, not
   a shelf post. Mapping stopped in contact; both inspection policies then
   started from that same touching physical checkpoint and recorded a contact
   on their first simulation step. Our phase counters were one mapping contact
   and one inspection contact per policy, rather than the exact counts stated
   in the incoming report. Aggregate per-policy metrics include mapping.
5. **Ordinary-grid doorway stall.** Navigation records now include target kind,
   odometry progress anchor and turn extent. Terminal results retain static and
   raw route diagnostics. No original trace was available to identify the
   precise cause of the reported 10/14-point run. It is not attributed to the
   teammate's added points without evidence.

## Low-obstacle observability

The confirmed shelf edge lies below the primary lidar plane and above the sonar
ring's central rays. Software cannot infer an unobserved shelf board from a
clear high scan. An additional simulated planar `safety lidar` is mounted at
(0, 0, 0.165) m relative to the robot, scanning a full circle with 360 rays. At
the settled robot height its scan crosses the lowest board above the chassis.
It has no physical
collider; the Pioneer collision geometry, shelves, walls and door widths are
unchanged. Required worlds and the sensor-transform validator are updated.
Legacy configurations can omit it, but the delivered compact and factory
configurations explicitly require this device.

The primary lidar continues to drive ICP and localisation measurements. The
auxiliary scan is transformed with its own sensor origin for braking and
records a separate occupancy-evidence layer anchored to SLAM keyframes. The
2D collision map retains occupied evidence at either height; a primary ray
passing above a board cannot clear a low-layer hit. Rejected SLAM frames cannot
add low-layer occupied evidence. Replay retains the additional scans.
`map.json` is the union used by navigation. `primary_lidar_map.json` is used
only for primary-lidar localisation likelihoods. Both freeze and resume keep
these roles separate; loading a multi-height map without its measurement map
is refused with an explicit rebuild instruction. Rebuild frozen maps after
updating the sensor/world/controller together.
All sixteen sonar observations now participate in mapping recovery as well as
inspection. Contact point coordinates are logged by the evaluator only and are
never supplied to the controller.

**The map resolution and sensor setup changed.** Old and new experiment results
must not be pooled as the same platform/protocol. Both baseline sampling and the
team's sampling options need fresh paired runs with identical sensor settings.

## Intermediate failures retained

The `nov23_final_*` names belong to the first batch, not to final acceptance.
That batch exposed a layout-0/seed-3 return timeout and a diagnostic JSON
serialization error. A diagnostic-only rerun preserved the actual failure as
`dynamic_obstacle_timeout` after all 12 measurement stops, rather than leaving
an unexplained `no_result`. Navigation and localisation were then given their
separate maps. A full-circle low scan replaced the first front-mounted scan
after the latter still missed side/rear shelf contacts in a sampling-options
run. The partially run `nov23_height_*` attempts were explicitly interrupted
when review found that their controller still routed on the measurement map;
their recordings and interruption reasons are retained. None of these runs
is promoted to current-source acceptance.
The `nov23_validated_*` attempts are also intermediate comparisons. Final
acceptance uses `nov23_release_*` and `nov23_guard_grid_l2s0`, with matching
runtime/configuration/world hashes; trial names alone do not certify a revision.

## Verification status

Final runtime: `6355508`. All **18 current-source inspection outcomes across
nine paired experiments passed**: completed mandatory grid cells, physical
return within 0.35 m, and zero combined mapping/inspection contacts. This
covers all six incoming layout/seed combinations with ordinary grid
sampling, plus sampling-options pairs for (0,1), (0,4) and (2,4).

Conditions: Windows, Webots R2025a, static compact scenes, low noise,
0.25 m/s, 1.2 m candidate spacing, 0.1 m occupancy cells, 0.32 m planning
radius, and a 1800 s simulation limit. Per-phase configurations preserve
the runner's explicit overrides of delivered defaults. Each policy pair
shares its learned map and restored physical checkpoint; separate option
groups can have different mapping histories and are safety regressions,
not a controlled temperature-strategy comparison.

| Setup | Layout / seed | Stops U / A | Mandatory cells covered U / A | Optional abandoned U / A | Maximum true return error (m) | Contacts U / A |
|---|---|---|---|---|---|---|
| Grid | 0 / 1 | 9 / 9 | 9/9 / 9/9 | 0 / 0 | 0.145 | 0 / 0 |
| Grid | 0 / 3 | 8 / 8 | 8/8 / 8/8 | 0 / 0 | 0.099 | 0 / 0 |
| Grid | 0 / 4 | 8 / 8 | 8/8 / 8/8 | 0 / 0 | 0.125 | 0 / 0 |
| Grid | 1 / 1 | 10 / 10 | 10/10 / 10/10 | 0 / 0 | 0.271 | 0 / 0 |
| Grid | 2 / 0 | 8 / 8 | 8/8 / 8/8 | 0 / 0 | 0.153 | 0 / 0 |
| Grid | 2 / 4 | 8 / 8 | 8/8 / 8/8 | 0 / 0 | 0.087 | 0 / 0 |
| Sampling options | 0 / 1 | 11 / 17 | 9/9 / 9/9 | 7 / 1 | 0.040 | 0 / 0 |
| Sampling options | 0 / 4 | 11 / 16 | 8/8 / 8/8 | 9 / 1 | 0.163 | 0 / 0 |
| Sampling options | 2 / 4 | 8 / 10 | 8/8 / 8/8 | 8 / 8 | 0.160 | 0 / 0 |

Maximum independently checked physical return error: 0.271369 m.
The archive retains 36 trial directories and 78 policy-outcome rows,
including original-platform failures, intermediate failures and explicitly
interrupted revisions. Only matching final-runtime hashes count toward
the 18 accepted outcomes. Optional abandonment is not hidden by a
`complete` mission label; cell-by-cell mandatory coverage is verified
separately. No original Linux recording or full-factory/dynamic campaign
is certified by these static Windows reruns.

Run component regressions with:

```powershell
python scripts/test_navigation_regressions.py
python scripts/test_autonomy.py
python scripts/test_integration.py
python scripts/test_localisation.py
python scripts/validate_factory_integration.py
python temperature_mapping/tests/test_heat_map.py
python temperature_mapping/tests/test_inspection_sampling.py
```

The checked component suite comprises 107 unit tests, the factory geometry
validator and both temperature scripts. Final simulation batches limit BLAS
threads to one to avoid competing numerical thread pools during parallel
simulations; this is recorded in `release-batch-plan.json`. That final batch
uses one source snapshot frozen before any queued job starts. The earlier
batch plans are historical scheduling records; archived per-trial source
hashes, rather than batch names or labels, determine implementation identity.
Installed dependency versions are retained in `environment.json`. The factory
preservation validator requires a Git checkout with its baseline history;
recording replay and physical-trace verification also work from the ZIP.

Reproduce the same-recording doorway diagnosis without Webots:

```powershell
python scripts/replay_navigation_regression.py --output replay-output
python scripts/verify_navigation_regression_evidence.py
```

`evidence-index.json` separates current-source runs from original-platform
comparisons, pilots and interrupted revisions. Runtime, configuration and
world hashes are checked against archived source files. `outcomes.csv` retains
unsuccessful outcomes. Physical return and contact counts are recomputed from
retained ground-truth traces; those traces are evaluation-only. Mandatory grid
coverage is checked by cell identity. Optional snapped/refinement points that
were abandoned are reported separately, not described as completed samples.

The incoming cases are layout/seed (2,0), (2,4), (0,3), (1,1), (0,4) and
(0,1). Targeted runs and source manifests will be retained here, including
failures. Passing Windows reruns do not by themselves certify Linux behaviour
or the complete formal study.
