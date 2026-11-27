# Autonomous exploration and paired experiments

Install `requirements.txt` into Webots' configured Python interpreter. The motor
owner remains `robot_interface`; the robot remains Pioneer3dx with the existing
wheel, camera and lidar geometry. No ROS setup is required.

When a refreshed map disconnects an active frontier, exploration invalidates
the old route and takes a fresh scan at that viewpoint once. Disconnected
goals remain pending until a measured map reconnects their routes; exhausting
reachable choices while any remain is an incomplete result, never a successful
map of the smaller component. Recovery viewpoints are included in the summary.

## Run a mission

The original factory world still starts in manual mode. E starts reachable-frontier
exploration; W/S/A/D or Space cancel it. H freezes the map, N/B start uniform or
adaptive inspection as before. M still exports a stopped mapping snapshot.

Open `worlds/pharmaceutical_plant_autonomous.wbt` for automatic startup. It selects
`config/inspection_factory.json` and runs exploration, stopped SLAM optimisation,
map handoff, inspection and return. Default strategy is uniform. Regenerate an
adaptive variant from the repository root with:

```text
python scripts/prepare_autonomous_world.py --strategy adaptive --site-size 112 56
```

The factory setting allows 0.3 m/s and 0.6 rad/s autonomous commands. Actual speed
is reduced for turns, arrival and the independent braking guard. Manual speed
remains 0.12 m/s. Raising speeds beyond the configured supported range is rejected.

For a small demonstration, open `worlds/inspection_demo_autonomous.wbt`. The separate
environment supervisor supplies only measured temperature to the robot.

The autonomous factory includes four physical perimeter barriers around the
112 by 56 m site. Webots' floor collision plane continues beyond its visible
rectangle; an open exterior doorway otherwise permits unbounded exploration.
The barriers are sensor-visible scene geometry. No site coordinates are passed
to the robot. The original manual factory world is preserved.

## What autonomous completion means

Frontier goals lie in inflated known-free cells within sight of an unknown/free
boundary. Rays through occupied or unknown cells cannot justify a goal beyond a
wall. A* and live obstacles are shared with inspection. A failed goal is retained
as unresolved, and timeout, unsafe map start or estimator failure never becomes a
successful mission. Global navigation progress uses remaining planned route
length. Inspection also tracks encoder motion across global/local route changes,
so a valid detour is not timed out by switching between unlike distance metrics.
An old viewpoint that becomes unsafe after a map update is discarded and
reselected; it does not permanently blacklist the surrounding doorway.

If a combined forward/turn sweep is blocked, a separately checked turn-only
command may still align the robot. Short clearance recovery can select other
sensor-checked motions; reverse is restricted to the recently traversed trail.
Map-frame corrections invalidate that trail. Stops/manual overrides cancel
recovery immediately. Scan coverage uses unwrapped encoder yaw extent, so
reversing/oscillating cannot falsely count as a full sweep.
Sweeps have a time budget (12 s for the factory, 30 s by default). A narrow aisle
can end with a recorded partial sweep; unobserved cells remain unknown. A missing
route triggers a slow guarded observation turn for at most 25 s before the
frontier is recorded as unresolved.

Inspection can defer a temporarily blocked candidate without deleting it or
recording a sample. When no complete live-clear route exists, a contiguous clear
prefix of the static route provides a staging point. Dynamic blockage has a
60 s waiting budget; static map blockage retains its 15 s budget. Nearby
obstacles can trigger up to three known-clear waiting-place backoffs between
samples. A live inflation margin covering the current cell may be exited only
through statically clear cells with nondecreasing distance to observed hits,
within a 0.6 m radius and 0.8 m prefix length. Actual motor commands remain guarded.

Inspection owns its recovery motions; an independent recovery controller cannot
overwrite a committed local route. Circular A* remains the normal planner. A
bounded SE(2) search handles narrow passages using the Pioneer collision body,
known cell areas and current lidar returns. Raw known-free paths guide searches
through doors; they do not authorise motor commands. The local search includes
short straight and curved motions and in-place turns, with a fixed 12,000-node
budget. A blocked first motion cannot be accepted as an executable route.
Curved primitives retain their waypoints and use bounded pure-pursuit steering;
they are not compressed into a straight segment. Reachable staging routes take
priority over a clearance-only observation turn.
If a histogram correction places the padded body partly inside an already
occupied map cell while its centre is free, local escape can only reduce that
existing overlap. It cannot intersect any new blocked cell, exempt unknown
space, alter map occupancy, or remain in the margin beyond 0.6 m of travel.

The body envelope encloses the official R2025a body and wheel collision shapes
using two padded discs. The planner and inspection braking guard use the same
shape. See the [official Pioneer3dx model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/adept/pioneer3/protos/Pioneer3dx.proto).
Local route tracking anchors continuous encoder motion to its map pose so that
histogram cell jumps do not send the robot back to an old turn waypoint.
Disagreement above 0.5 m or 0.5 rad invalidates the cached route and requests
replanning; a long local manoeuvre cannot ignore a large localisation correction.
The route endpoint tolerance also leaves space for the follower's 45 mm tolerance
inside the mission arrival radius, including finer maps.

Local reverse escape is limited to 0.16 m at 0.08 m/s. It requires a recent
encoder trail or fresh clearance from all eight existing rear sonar sensors.
The central four require 0.4 m; oblique and side-facing sensors use 0.3 m and
0.1 m respectively. Calibration follows the [official sensor lookup table](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/adept/pioneer3/protos/Pioneer3DistanceSensor.proto).
Missing or invalid readings do not grant permission. Reverse permission is
rechecked during execution, and the known-map body and braking checks remain
active. All sixteen sonar sensors supplement inspection's live obstacle planner
and braking sweep, including rear corner swings during a turn. Sonar readings
are logged separately; they are not fed into SLAM as lidar beams.
The sensor model can miss oblique surfaces. A zero no-hit sonar reading alone
does not establish that every point behind the robot is physically clear.
A failed pose search can request an observed clearance-improving
turn of at most 0.6 rad before retrying; it cannot fabricate a sample.

Rejected motor requests retain their waiting state across idle steps. A rejected
static-route prefix cannot continually restart the waiting deadline. Deferred
candidates are retained, and progress requires measured movement or a completed
sample. Experimental results and remaining failures are recorded separately in
the [control audit](validation/2026-11-20-control-audit/README.md).
Return retains the exact entrance coordinate in the learned map frame, rather
than snapping it to a cell centre. Final steering and the 0.12 m estimated
return tolerance use that continuous coordinate. The experiment observer still
requires an independent physical return error below 0.35 m.

An explicit positive-infinity lidar no-return clears to the sensor's maximum
range. NaN/null stays invalid. Finite/max-range returns are distinguished in the
recording so replay reconstructs the same observation. Rank-two parallel-wall scan matches are optionally
accepted with rank-two information: along-wall motion remains the encoder
prediction, with its own odometry uncertainty. No synthetic scan constraint or
world-coordinate correction is introduced.

The factory explicitly enables `allow_odometry_mapping` for open areas and
rejected scans: measured ray interiors may accumulate free-space evidence at
35% weight, but those scans never add occupied endpoints. This is an explicit
dead-reckoning fallback with growing pose uncertainty, not a claimed successful
ICP correction. The standalone SLAM default keeps this option disabled. An
exploration map may temporarily have no occupied landmarks, but frozen-map
localisation still requires occupied landmarks before a handoff can succeed.

Door observations recorded while mapping are anchored to keyframes. At the
stopped handoff, the optimised graph rebuilds their map and the robot's crossing
history. `perception_checkpoint.json` restores that same room state for paired
inspection restarts, including when exploration ended inside a storage room.

Factory sweeps cover 2.25 radians: together with the 240-degree lidar this covers
all headings without a complete extra revolution. Compact layouts retain full
revolution sweeps. Room-perception camera processing continues on its own cadence.

The explorer certifies only its conservatively reachable observed component.
Closed doors, missing sensor returns, SLAM drift and unobservable low obstacles
can leave rooms unvisited. `no_reachable_frontiers` is not independent proof of
complete factory coverage. Compare with offline truth coverage where available.

## Large maps and local tracking

The learned navigation map remains global and at 0.2 m resolution. Factory
localisation maintains a 24 m square Grid Markov window at that same resolution,
not a silently downsampled navigation map. The global distance field is reused.
Recentring transfers the current belief in global coordinates and records any
discarded probability. Probability at an artificial boundary, an excessive
odometry jump or a broad initial SLAM prior stops tracking rather than silently
reinitialising or claiming global relocalisation. Window size and state budget
are explicit config values. It is local pose tracking, not kidnapped-robot recovery.
Fresh LiDAR scans also correct the belief while stopped, at a default 0.5 s
period. Pending subcell encoder motion is included in the sensor transform and
propagated once in the output pose; it is not repeatedly diffused into the grid.

Graphs above 200 poses use sparse Hessians and solves. Small graphs retain the
original dense path. Occupancy ray traversal deduplicates identical integer rays.
SciPy's exact distance transform accelerates repeated map loading; standalone
NumPy-only localisation retains its earlier chamfer fallback.

The factory additionally enables local tracking reanchors after five rejected
keyframes. A usable new scan can become the next local reference on the same
odometry graph; that rejected reference itself adds no occupied endpoints.
Later successful matches resume relative scan constraints, without resetting
global coordinates or claiming global relocalisation. The factory uses a 0.1
singular-value observability ratio to leave weak corridor directions to
odometry. Standalone SLAM keeps reanchoring disabled and its earlier 0.01 ratio.

## Reproducible experiments

Run from the repository root, using the same Python interpreter as Webots:

```text
python scripts/run_inspection_experiments.py --webots "D:/Webots/msys64/mingw64/bin/webots.exe" --output logs/experiments_static --layouts 0 1 2 --seeds 5 --noise low --speed 0.25 --spacing 1.2
python scripts/report_inspection_experiments.py logs/experiments_static/results.json
```

Each layout has a corridor, door opening, storage space, three-level shelf and
ArUco signs. Partitions and obstacles differ between layouts. These are compact
layout experiments; the 112 by 56 m factory is a separate validation case.

Each launch writes `launcher_outcome.json`, including the owned PID, wall-clock
outcome and cleanup result. macOS/Linux launches have a new session; a wall
timeout sends TERM and then KILL to that launch's process group before reaping
the parent. Windows cleanup targets that PID and its descendants with
`taskkill /PID ... /T /F`. No process-name-wide cleanup is used. Interrupts also
clean up the owned process tree. Failed cleanup stops the batch rather than
launching further simulations beside a stuck instance. Startup/timeout failures
are retained in pair/policy results and remain distinct from navigation outcomes.
`--wall-timeout` must be finite and positive. Test this on each experiment host:

```text
python scripts/test_experiment_launcher.py
```

The runner freezes a source/config/template snapshot and writes a SHA-256
manifest before starting. Each layout/seed maps once. Both policies load the
same frozen map, SLAM uncertainty, true physical checkpoint and noise seed in
separate copied projects. Ground truth restores physical experiment state and
is used offline for evaluation; it is never passed to robot decisions. The
vertical position and full axis-angle rotation are restored, preserving
the settled body tilt rather than resetting the checkpoint to a level spawn.
This restores the body transform, not a complete physics-engine checkpoint;
wheel/caster dynamics settle again at restart, and any contact is retained.
Both
policies must produce identical candidate sets before a pair is considered
comparable. Failed mapping, missing results and incomplete navigation are kept
in the report, including skipped policy runs; they do not disappear from totals.

The hidden temperature field contains two Gaussian sources and independent
temperature noise. Sampling waits 0.6 s for the wheels to settle and then requires
three fresh readings. Leaving the arrival region clears partial readings. Evaluation labels
connected accessible above-threshold regions from the *summed* field, rather
than assuming every Gaussian centre is a distinct accessible hotspot. Matching
uses a fixed 0.35 m region tolerance, with one-to-one final cluster assignment.
Outputs include recall versus estimated distance, false-positive clusters,
distance to matched regions, mapping/inspection position RMSE, mission duration,
estimated distance, mapping/inspection contact events and independent physical return success.
The offline report includes `evaluated_results.json`, preserving the raw input
and recording its reporting implementation hash. Earlier snapshots that counted
only inspection contacts are corrected from retained mapping truth logs; absent
evidence stays null. Low shelves below the LiDAR scan plane remain a known
perception limitation and can produce contact despite a completed route.
No-hotspot recall is null, not a fabricated 100%. Position error is distance to
the true above-threshold region; source-centre error is not the same metric.

```text
python scripts/run_inspection_experiments.py --webots "D:/Webots/msys64/mingw64/bin/webots.exe" --output logs/experiments_dynamic --layouts 0 --seeds 1 --noise none --speed 0.25 --spacing 1.2 --dynamic
```

The dynamic case uses a physical 20 kg cart at 0.15 m/s across the return corridor
at y = -1.5 m by default. `--cart-y -1.95` explicitly selects a separate
passing-lane scenario. The default remains the central-blockage stress case;
passing-lane success must never be reported as resolving the central case.
The selected lane is included in the raw report and CSV. It yields to a robot
ahead within 0.75 m. This is a reciprocal-yield scenario, not an adversarial cart
or a claim of avoidance of an object that deliberately rams a stopped robot.
Actor yield steps and collision events are logged in the truth stream. Actor
routes and true robot positions are never sent to the navigation controller.
The cart's low centre of mass and 0.02 floor-contact friction approximate a
rolling base. Actual motion is verified from observed displacement and patrol
span; a velocity command alone is not dynamic-test evidence. Earlier high-friction
box tests could leave the actor parked and must not be called moving-cart tests.
The dynamic fixture also extends `physicsDisableTime` beyond the experiment
duration: a cart that sleeps while yielding may otherwise remain parked despite
later velocity commands. This changes only generated dynamic experiments.
The truth log records `actor_command_m_s`, and the offline audit checks physical
displacement during commanded movement. `drive_tracking_verified` rejects
continuous stalls longer than two seconds; intentional yielding is excluded.
Older recordings without commands have an unknown drive-tracking result.
`patrol_observed` alone only establishes aggregate span/distance, not uninterrupted
operation or successful resumption after yielding. Neither metric establishes
successful robot navigation; mission completion and contacts are scored separately.

When live and static inflation margins overlap at a doorway, the bounded escape
prefix may cross both margins only through known-free cells. An existing static
margin cannot worsen; an already statically clear robot can use any inflated-free
passage without having to stay as far from the walls as its original position.
Distance to observed live hits cannot decrease. It never crosses an actual
hit cell, and the braking guard checks each movement. This is a way out of
conservative margins, not permission to traverse occupied or unknown space.
After three seconds of blockage, an available holding route takes priority over
a short staging prefix. Staging uses the same arrival tolerance as navigation,
so repeatedly turning toward an already-reached grid cell cannot indefinitely
prevent yielding. Backoff budgets, sample requirements and failure timeouts remain.
Increasing live inflation and extending the generic retreat distance were both
tested without resolving the central blockage. Those experimental changes were
rejected; the original inflation radius and local-search fallback are retained.
The current holding search separately considers mapped open bays within 2 m,
requiring at least 0.25 m additional static clearance and 0.35 m additional live
separation, with a known-clear route of at most 3.2 m. Such a route has a 25 s
budget; ordinary local retreats retain 15 s. `shelter_backoffs` records actual
selection. This does not establish that a bay exists or resolves every deadlock.

Side refuges may instead provide at least 0.8 m lateral displacement relative
to the nearest observed live hit, without being wider than the current junction.
They retain known-free A*, the 2 m search radius, 3.2 m route bound and live
clearance gain. They may be selected after 0.5 s of a blocked route, before the
obstacle closes the doorway. Ordinary longitudinal retreats retain their 3 s
wait and 0.35 m proximity condition. `lateral_backoffs` counts side selections.
At a holding point the robot stops for at least 3 s, then requires a live-clear
route to the retained sampling target for 2 continuous seconds before departing.
A persistently blocked route fails with `holding_route_timeout` after the
configured dynamic waiting limit; samples are never fabricated or discarded.
See the [lateral-refuge trials](validation/2026-11-20-lateral-refuges/README.md)
for historical failures, and the
[26 November moving-cart acceptance](validation/2026-11-26-dynamic-obstacles/README.md)
for the source-pinned six-run paired campaign and its limits.

Inspection advances its route past a corrected pose's
current cell. A pose correction off the active route triggers immediate
replanning instead of waiting for the normal planning interval. Past waypoints
are not steering targets, and the obstacle and sampling checks remain active.

`--load-map PATH` is an experimental checkpoint restart. Outside the runner,
the operator must restore the matching physical pose before using it. It does
not magically localise a robot spawned elsewhere on the floor.

`scripts/replay_recovery_checkpoint.py` prepares a retained checkpoint with
local map paths on Windows or Mac. When an archived policy timed out without
a mission file, its paired policy may provide the original required-point
identities only after exact configuration, noise, field, world and spawn
agreement (apart from the strategy argument). Both missing contracts or a
mismatched pair are rejected before launch. The source contract digest is
recorded and checked again during audit. The replay still needs its own
mission and physical observations; paired samples never count as new results.
For example, first inspect the retained timeout inputs with:

```text
python3 scripts/replay_recovery_checkpoint.py --phase docs/validation/2026-11-26-repaired-five-seed-dynamic/layout_2_seed_2/adaptive --output /path/to/new/replay --prepare-only
```

Then choose another new output path and replace `--prepare-only` with
`--webots /path/to/webots --port 1690` to run it with project dependencies
installed. Check `acceptance.json`; a normal simulator exit alone does not pass.

## Checks and evidence

Inspection requires an estimated entrance distance below 0.08 m before
completion, leaving allowance for localisation error within the separate
0.35 m physical acceptance limit. A central-cart baseline completed every
measurement but failed physical return at 0.357577 m with the former 0.12 m
estimated stop. The stricter stop passed all six paired dynamic missions,
the exact failed checkpoint, and two static regressions. The worst physical
return was 0.325928 m; this remains a small margin, not an accuracy guarantee.
Run `python scripts/verify_dynamic_acceptance.py --historical --require-pass`
to audit that campaign's retained raw evidence after later runtime changes.
The [five-seed moving-cart study](validation/2026-11-26-five-seed-dynamic/README.md)
extends this to 30 planned outcomes on runtime `a4d6731`, with randomised
hotspots and every failed mission retained. It exposes dynamic waiting
timeouts, including an uncertain-map footprint overlap and a separate
known-free body with no live circular escape/holding route. Its rejected
early-refuge prototype is evidence of an unsuccessful experiment, not a
deployed recovery fix. Run `python scripts/verify_dynamic_study.py --historical` for the
full audit; adding `--require-pass` rejects a study with failed missions.
Native Mac and whole-factory dynamic validation remain pending.

The [bounded-correction and guarded-refuge recovery report](validation/2026-11-26-encoder-refuge-recovery/README.md)
records the subsequent repair: both original failures, eight other dynamic
checkpoint runs and two static checkpoints pass physical acceptance (12/12),
with zero contacts and a maximum physical return error of 0.222368 m.
This is selected checkpoint coverage, not a replacement 30-outcome campaign.
Run `python scripts/verify_refuge_recovery.py --historical --require-pass` to audit
that runtime's retained records. The report includes portable replay
instructions for a new Mac run; native Mac validation is still pending.

A localisation correction that leaves strict known-free full-body space may
retain a safe encoder continuation for at most 3 s and 0.3 m per episode.
The belief and map remain unchanged; expiry restores the original estimate.
That version's early refuge selection required 2 s of encoder stagnation.
After the existing minimum wait and continuous-clear interval, it could
release onto a validated body manoeuvre prefix without certifying a whole
route to the retained target. The later selected qualification below adds a
logical-progress escape and a live-clear suffix requirement.
Mandatory samples, backoff limits, live guards and physical return
criteria remain unchanged. One repaired run took 767 s, so this establishes
completion for these cases, not an efficiency improvement or general liveness.
The report preserves unsuccessful and unselected prototypes separately and
explains the static optional-point compatibility check against pre-fix main.

The subsequent [fresh repaired-runtime five-seed campaign](validation/2026-11-26-repaired-five-seed-dynamic/README.md)
reruns all 15 mapping/inspection pairs on the same frozen recovery code.
It accepts 28/30 outcomes: both previously failed IDs pass, while layout 1
seed 3 adaptive ends with a dynamic-obstacle timeout and layout 2 seed 2
adaptive reaches the wall timeout while returning, without a mission result.
All observed mapping/inspection contacts are zero; the maximum physical
return error among completed missions is 0.222368 m. These are fresh maps,
so the ID comparison is descriptive, not an identical-checkpoint causal test.
No failed outcome is replaced by a later retry. Audit with
`python scripts/verify_dynamic_study.py --evidence docs/validation/2026-11-26-repaired-five-seed-dynamic --historical --require-pass`;
the gate correctly exits nonzero for the two failures. Native Mac and
whole-factory validation remain pending.

The [planned-turn investigation](validation/2026-11-26-planned-turn-investigation/README.md)
retains an additional unchanged-source timeout and a separate successful
complete-refuge prototype replay (layout 1 seed 3 adaptive, 8/8 required,
zero contacts, 0.041625 m physical return). It also reproduces a compressed
long turn whose shortest-angle follower command takes the opposite direction
and is refused by the map check. Revised stagnation-gated turn candidates pass
135 component checks each; their physical results were pending at that
report's snapshot. Audit this mixed-outcome historical record with
`python scripts/verify_planned_turn_investigation.py --historical`.

The subsequent [guarded-turn qualification](validation/2026-11-26-guarded-turn-qualification/README.md)
qualified the previous combined runtime: **14/14 physical checkpoint runs**
(12 dynamic, two static), all mandatory points, zero observed contacts,
maximum physical return error **0.249728 m**. Both new campaign failures pass
on that same source. The turn-only intermediate still fails one case and is
retained separately. The original 28/30 study remains unchanged.
Run `python scripts/verify_guarded_turn_qualification.py --historical --require-pass`
for that historical source and physical audit. This qualification does not establish
a fresh 30-run result, native Mac completion or whole-factory certification.


The current [productive-translation recovery](validation/2026-11-26-translation-refuge-recovery/README.md)
passed **30/30 fresh dynamic inspection runs**, following 15 fresh mappings
(three layouts, five seeds, both policies), plus two static checkpoint controls.
Every mandatory sample and repeated reading passed, observed physical contacts
were zero, and maximum physical return error was **0.302118 m**, below 0.35 m.
The exact installed runtime also passed **175 component/regression checks**.
Two additional dynamic checkpoint controls passed separately; they are not
pooled into the fresh campaign denominator.

The previous guarded-turn runtime's fresh campaign passed only **28/30**:
layout 1 seed 1 uniform timed out with 8/10 mandatory samples, and layout 2
seed 4 adaptive reached a holding-route timeout. These observations remain in
[their complete campaign](validation/2026-11-26-guarded-five-seed-dynamic/README.md).
The new fresh campaign passes both cases. Logical goal nonprogress for 30 s
now requires at least 2 s without encoder translation progress before it can
request retreat; a productive detour may initially increase goal distance.
Existing independent encoder-stall recovery and all live safety checks remain.

```text
python scripts/verify_translation_refuge_recovery.py --require-pass
python scripts/verify_dynamic_study.py --evidence docs/validation/2026-11-26-translation-five-seed-dynamic --require-pass
```

These are Windows Webots R2025a compact-layout tests with low noise and a
central moving cart. Native Mac reruns, whole-factory missions, broader obstacle
behaviours and noise/source-count sweeps remain separate work. The previous
14-checkpoint qualification is historical and does not substitute for this
fresh 30-run result.

Compressed turns now retain signed planned angular extent. Safe shortest
turns remain preferred; after the existing encoder stagnation gate, a refused
opposite-direction shortcut can try the planned long direction through the
same live guard and full-body map checks. Repeated turning without approaching
the logical goal for 30 seconds can request the existing bounded backoff.
Refuge release recertifies a fresh body route every 0.5 seconds and requires
a live-clear global suffix from any staging endpoint to the original target.

Inspection consumes a drive-guard veto once, as feedback on the previous
command. An idle replan or sampling-target change cannot retain that veto
indefinitely; every new motor command still passes the independent live-scan
guard. Retrying a rejected route does not restart the motion-progress deadline.
After eight seconds without meaningful encoder translation and more than
0.6 rad of turn extent, inspection requests a committed full-body route rather
than repeatedly chasing changing global waypoints. This does not change the
robot footprint, scan inputs, wall geometry, or sampling requirements.

The [25 November guard-feedback report](validation/2026-11-25-guard-feedback/README.md)
separates replayed observations from physical checkpoint reruns of the supplied
Mac failures. The replay tool supports `--assert-no-idle-latch`; its frozen
poses cannot demonstrate physical completion after the command first diverges.

The [20 November recovery report](validation/2026-11-20-frontier-recovery/README.md)
records final static regressions, an additional random seed, moving-cart
failures, and the unsuccessful intermediate implementations. It distinguishes
navigation completion from hotspot recall and full-factory certification.

```text
python scripts/test_autonomy.py
python scripts/test_integration.py
python scripts/test_localisation.py
python scripts/test_pose_correction_guard.py
python scripts/test_refuge_recovery.py
python scripts/test_guarded_turn.py
python scripts/test_logical_refuge.py
python scripts/test_recovery_replay.py
python scripts/test_refuge_audit.py
python scripts/validate_factory_integration.py
```

The autonomy tests include corridor observability, an actual factory-sized grid
exceeding the old full-belief state budget, repeated window transfers, sparse vs
dense graph equivalence, inaccessible wall-frontiers, region matching and map
frame alignment. They are component checks, not proof of a complete factory run.
The experiment report must be inspected for unsuccessful seeds before drawing
conclusions about policy efficiency or reliability.
