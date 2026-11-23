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
2. **Entrance refusal diagnostics.** The refusal gate remains conservative.
   Logs now distinguish a raw known-free connection from an inflated route and
   retain start/entrance cells, resolution, radius and progress information.
   A raw centreline is never treated as an executable body path. The reported
   layout-2/seed-4 frozen map remains unavailable for direct offline diagnosis.
3. **Exploration progress.** Mapping navigation previously relied on route
   length despite map refreshes and pose corrections. It now observes encoder
   movement independently of those changes. Local route resets also no longer
   restart the allowance for repeating the same turn oscillation. This fixes
   reproducible progress-accounting defects; it does not establish the cause of
   every reported `unresolved_frontiers` outcome.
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
(0.19, 0, 0.15) m relative to the robot, scanning 2.8 rad with 181 rays. At the
settled robot height its scan crosses the lowest board. It has no physical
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
All sixteen sonar observations now participate in mapping recovery as well as
inspection. Contact point coordinates are logged by the evaluator only and are
never supplied to the controller.

**The map resolution and sensor setup changed.** Old and new experiment results
must not be pooled as the same platform/protocol. Both baseline sampling and the
team's sampling options need fresh paired runs with identical sensor settings.

## Verification status

Component checks and targeted physical reruns are in progress. The initial
low-scan pilot completed layout 0/seed 4 under both policies, with actual return
and zero contacts; its frozen source precedes the final diagnostic-only edits.
It is not silently promoted to final-source acceptance.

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

The incoming cases are layout/seed (2,0), (2,4), (0,3), (1,1), (0,4) and
(0,1). Targeted runs and source manifests will be retained here, including
failures. Passing Windows reruns do not by themselves certify Linux behaviour
or the complete formal study.
