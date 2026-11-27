# Shared inspection controller

The factory uses Pioneer3dx, one `robot_interface` motor owner and `--slam --rooms`.
Install `requirements.txt` into the Python interpreter used by Webots.
For a smaller starting point, open `worlds/inspection_demo.wbt`. It reuses the
original room/corridor geometry and includes a separate two-hotspot test field.
Rotate to observe the room, drive to fill unseen gaps, then use H and N/B.

## Operating sequence

1. Drive with W/S and A/D to observe the room and corridor. A/D are fixed yaw
   commands, including in reverse. Speed remains 0.12 m/s; Space stops.
2. M stops, waits for the wheels to settle and saves a SLAM snapshot.
3. H stops, exports the learned map and initialises Grid Markov with the final
   SLAM pose and uncertainty in the same frame. Mapping then stops changing it.
4. After H succeeds, N starts uniform sampling; B starts adaptive sampling.
   W/S/A/D, Space, M or H cancel the mission and save a partial result.

Oversized maps, invalid initial poses and insufficient known-free clearance are
rejected; no map crop or pose relocation happens silently. Failed handoffs latch
a motor stop; Space acknowledges the error. Each retry uses a new output path.
At the SLAM keyframe limit the robot stops deliberately; H can freeze the map.
M does not reset the keyframe count. Configure resolution/state budgets explicitly
in `config/inspection.json` before attempting a full-factory map.

RoomPerception is called every simulation step and gates camera frames itself.
During mapping it identifies door signs with `pose=None` and retains robot-frame
observations anchored to SLAM keyframes. After H the optimised graph transforms
those observations and the crossing history into the final map frame. The
restored room/marker checkpoint is also retained for paired restarts. Between
gated filter updates, only unconsumed encoder motion is propagated.

## Known-map inspection prototype

Both policies use the same reachable 0.8 m lattice of candidate points and the
same completion rule. Uniform uses serpentine order. Adaptive changes only the
order using warm-area observations and travel distance.

A* blocks occupied, ambiguous and unknown cells, inflates them for 0.32 m robot
clearance and prohibits diagonal corner cutting. Live lidar hits add temporary
inflated obstacles, with periodic replanning and an independent immediate braking
guard. The sonar ring observes the main lidar's blind sector. Worlds with the
required low safety lidar also observe obstacles below the main scan plane;
configurations requiring that device refuse to start if it is missing. These
sensors do not establish visibility of every possible object. Reverse is limited
to 0.12 m/s. This is not lost-localisation recovery.

The robot stops for three fresh readings, at least 0.25 s apart. All must exceed
the configured temperature threshold to confirm an above-threshold sample.
Confirmations within 0.8 m are grouped into provisional hotspot clusters.
Positions are measured estimated poses, not target coordinates; room labels are
included when available. Temperature readings older than 0.5 s are not sampled.

After visiting all candidates the robot returns to the initial mapping pose at
map (0, 0). Start the robot at the intended mission entrance if this must be a
physical entrance rather than the scene's default spawn.
Blockage, lack of progress, timeout or manual intervention gives an incomplete
or cancelled result, never silent coverage. Inspection is refused if the robot
or entrance lacks known-free clearance. Observing only part of a room does not
establish complete room coverage.
With explicit `allow_start_margin`, a pose in a known-free inflation margin can
exit along a nondecreasing-clearance prefix under the live guard. The prefix is
bounded to a 0.6 m radius and 0.8 m travelled length, ending in fully clear space.
It never moves the estimated pose, clears occupied cells or crosses unknown cells.

Results in `logs/inspection_*.json` contain candidate cells, measured samples,
provisional detections, estimated travel distance, duration and return status.
They are not ground-truth recall or accuracy. Paired experiments still require
the same frozen map, initial conditions and controlled sensor-noise seeds.

Manual exploration is optional: E starts frontier exploration, and `--auto`
chains exploration, handoff and inspection. Automated paired layout experiments
and offline ground-truth metrics are described in [autonomy.md](autonomy.md).
Completion covers the conservatively reachable learned component, not a proof
that every room in the real floor has been found. Full-factory runtime outcomes
are reported separately from compact-layout results.

## Logs and checks

Schema-v1 sensor samples retain the original fields and add `pose_estimate`,
room labels, guard status and inspection state. Separate perception, handoff,
integration_error, inspection_started and inspection_refused events are timestamped.
Simulator truth remains only in the separate environment-supervisor log; the
estimator, perception and mission never read simulator position or plant metadata.

```text
python scripts/test_integration.py
python scripts/test_localisation.py
python scripts/validate_factory_integration.py
python perception/tests/test_eval_pipeline.py
```

The integration tests cover real module handoff and rejection, unconsumed motion,
keyframe stops, legacy configuration, Windows paths, retreat protection, A* detours
and two sampling policies completing a small deterministic offline route. Offline
results do not establish full-factory physical performance.

Live Webots validation on 19 November 2026 used the real controller/modules
with only scripted keyboard input in temporary copies. In the original small
room, both policies sampled the same 11 candidates with three readings each
and returned near the starting point, with zero observed elevated contacts.
The independent world-frame return errors were 0.227 m and 0.183 m. The field
was uniformly 27 C for this control-flow test; these are not hotspot-recall or
policy-efficiency experiments. The factory copy confirmed W01 and completed
the map handoff, but correctly refused inspection on insufficiently observed
space. The shipping two-hotspot demo was separately checked for startup only.
See [earlier integration evidence](integration_runtime_validation.json). This
paragraph describes the initial keyboard-controlled validation; subsequent
autonomous and moving-obstacle tests are documented separately in the autonomy
guide and their experiment reports.
