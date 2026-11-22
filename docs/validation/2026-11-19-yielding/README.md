# Yielding, cart motion and doorway recovery

This follows `f32bdd6`. It does not establish a completed full-factory mission.
The default central-cart stress test is retained. The new passing-lane test is
explicitly labelled as a different scenario, not a replacement success claim.

| Final-code experiment | Completed and independently returned | Incomplete | Policies skipped after mapping failure |
| --- | ---: | ---: | ---: |
| Static, layouts 0/1/2, seed 0 | 4 | 0 | 2 |
| Passing lane, layouts 0/1/2, seed 0 | 0 | 4 | 2 |
| Central stress case, layouts 0/1, seed 0 | 0 | 4 | 0 |

All executed inspection runs in these three suites recorded zero mapping plus
inspection contacts. Layout 2 stopped mapping with `unresolved_frontiers`, so
neither policy ran there. The four executed passing-lane policies passed the
command/displacement audit with zero commanded stall time, but all robot
missions remained incomplete. Thus a valid moving fixture and an offline
passing route are insufficient to establish successful avoidance.

The upstream `fbb072f` commit adds only `tools/hotspot_coverage.py`; it was
merged into the integration branch with its original history and exercised
separately. It changes no simulation runtime. Runtime manifests for the final
static, passing-lane and retained central-case evidence match the current
implementation exactly. The full source manifests also contain experiment
scripts, so their hashes differ when reporting or lane-selection options change.

## Changes retained

- A physical cart can enter sleep after yielding and remain parked despite
  subsequent velocity commands. Generated dynamic experiments now set an idle
  timeout beyond the experiment duration, preserving physical contact and
  velocity-based motion. The cart is never teleported or periodically reset.
- Truth recordings include the cart command. Offline evaluation compares each
  commanded interval with actual displacement; a continuous commanded stall
  over two seconds fails the drive audit. Intentional yielding is excluded.
  Old recordings without commands remain unverified for this check. Aggregate
  patrol span alone no longer qualifies the report's motion-verification flag.
- Bounded known-free escape can handle overlapping static and live inflation
  margins, with nondecreasing clearance to both mapped obstacles and measured
  hits. Actual hit cells and unknown/occupied map cells remain prohibited.
- A clear holding route takes priority after three seconds of blockage.
  Staging and ordinary navigation use the same arrival tolerance, preventing
  repeated turns toward an already-reached grid cell from starving yielding.
- `--cart-y` records the selected cart lane in the raw results and CSV. The
  default is still -1.5 m; -1.95 m selects a separately labelled passing lane.

Ground truth is confined to simulation, checkpoint restoration and offline
evaluation. The robot receives sensor measurements and estimated map poses.
Sampling candidates, repeated-reading requirements, return checks and contact
accounting are retained. Main has not been merged or rewritten.

## Why the central case remains difficult

The compact corridor is approximately 1.7 m wide. A centred 0.45 m cart leaves
approximately 0.625 m on each side, before the planner's 0.32 m robot radius and
grid-cell allowance are applied. The frozen-map diagnostic in
`corridor_geometry.json` finds an end-to-end route before adding the cart,
no route around its centred inflated footprint, and a route with the cart
at -1.95 m. This explains a limitation of the current conservative planner;
it is not a proof that every physical or time-dependent solution is impossible.
The diagnostic uses truth only offline and is never loaded by the robot.

The centred cart still needs successful temporal coordination or a different
footprint-aware planning method. Removing conservative clearance to make a test
pass is not accepted as a fix. A passing-lane run does not resolve this stress case.

## Validation and evidence

The component, integration and localisation regression command is:

```text
python -m unittest scripts.test_autonomy scripts.test_integration scripts.test_localisation
python scripts/validate_factory_integration.py
```

The final component suite has 56 passing tests. Factory validation preserves
786 collision shapes, the device/geometry contract and 1.04 m spawn-envelope
clearance. These checks are not evidence of a complete factory inspection.

`outcomes.json` retains all curated pilot outcomes, including incomplete runs.
Each scenario directory includes raw results, the independently evaluated
results, CSV, summary, plot and source/runtime manifests. Different fingerprints
denote different implementations. Pilot results must not be pooled into a
completion rate for the final code.

The final three-layout static run is `yield_final_static`; the final
three-layout passing-lane run is `passing_lane_final`. Both use seed 0, low
sensor/odometry noise, 0.25 m/s commanded inspection speed, 1.2 m sampling spacing
and separately restored physical checkpoints. This is a small regression suite,
not the full proposed three-layout by five-seed comparison.

The non-release `passing_lane_cart` pilot used the rejected, more distant
holding search. One adaptive run completed; uniform collected all seven samples
but failed its return. That isolated pilot success is retained and is not
credited to the final implementation.

`yield_priority_cart` records the central stress case with the retained planner
behaviour. All four policy runs remained incomplete, with no recorded contacts:
layout 0 sampled 5/7 for both policies, layout 1 sampled 2/4 for both policies.
Earlier `trail_retreat_cart` results remain in the sibling recovery report.

The zero idle-threshold pilot (`awake_cart`) did not reliably prevent the cart
from parking. Extending its idle timeout fixed that fixture failure, but did not
by itself complete the robot mission. Extra live inflation of 0.2 m and 0.4 m,
and more distant holding-point searches, were tried without resolving the central
case. They are recorded and were rejected from the final planner.

To run the two dynamic scenarios independently:

```text
python scripts/run_inspection_experiments.py --webots "D:/Webots/msys64/mingw64/bin/webots.exe" --output logs/central_cart --layouts 0 1 2 --seeds 1 --noise low --speed .25 --spacing 1.2 --dynamic
python scripts/run_inspection_experiments.py --webots "D:/Webots/msys64/mingw64/bin/webots.exe" --output logs/passing_cart --layouts 0 1 2 --seeds 1 --noise low --speed .25 --spacing 1.2 --dynamic --cart-y -1.95
```

Remaining work includes the central yielding deadlock, independent full-factory
mapping/localisation/inspection validation, low shelf-board perception below the
lidar plane, and the full paired experiment suite after autonomy stabilises.
