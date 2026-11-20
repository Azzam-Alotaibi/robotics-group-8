# Frontier recovery and corrected-pose route following

This follows `d41beab`. It covers compact room/corridor fixtures, not a completed
whole-factory mission. Both successful and unsuccessful intermediate trials are
retained in `outcomes.json`; final acceptance uses only the `frontier_final_*`
experiments and checks their runtime manifests against the delivered code.

## Changes

- A free frontier endpoint can become disconnected after SLAM refreshes the
  map. The explorer now checks the route, retains the unresolved endpoint, and
  takes one measured recovery scan per viewpoint. It cannot certify the smaller
  connected component as finished while a disconnected goal remains pending.
- Inspection advances past the current cell after a localisation correction.
  An off-route correction requests a new plan immediately. This avoids chasing
  an earlier corner, without cutting through unknown cells or relaxing braking.
- An already statically clear robot may escape live inflation through a
  narrower, still inflated-free passage. A robot already inside static inflation
  must continue increasing or preserving its static clearance.
- Yielding may select a mapped open bay with additional static clearance and
  distance from observed obstacles. This is a bounded recovery option, not an
  assumption that every corridor contains a usable passing bay.

## Final verification

| Final-code experiment | Completed and independently returned | Incomplete | Skipped |
| --- | ---: | ---: | ---: |
| Static, layouts 0/1/2, seed 0, spacing 1.2 m | 6 | 0 | 0 |
| Additional seed 1, layout 2, spacing 0.8 m | 2 | 0 | 0 |
| Moving cart, central lane, layouts 0/1/2, seed 0 | 0 | 6 | 0 |

All eight runs recorded zero mapping plus inspection contacts. Layout 2 seed 0
recovered one disconnected route using an actual fresh scan and completed
mapping in 171.968 s, with no pending disconnected or failed frontiers. Both
policies then sampled 5/5 candidates. The earlier baseline skipped both policies
after mapping failed in this layout. Seed 1 sampled 10/10 with both policies;
the earlier uniform run stopped at 2/10. Physical return errors across the eight
final static runs were 0.104–0.312 m, within the fixed 0.35 m acceptance threshold.
These are regression outcomes, not independent factory-scale localisation proof.

All six moving-cart missions ended with `dynamic_obstacle_timeout`, with zero
contacts. Both policies visited 5/7, 2/4 and 3/5 candidates in layouts 0, 1 and 2
respectively; unvisited candidates were retained. Every cart passed both physical
patrol and command/displacement audits, with approximately 2 m patrol span and no
commanded-motion stalls longer than the two-second limit. Thus the fixture was
moving, but collision-free stopping and bounded retreat did not resolve the
reciprocal-yield deadlock. Dynamic avoidance remains a failed acceptance test.

The frozen runtime fingerprint for these final suites is
`25b0706322bb9b76fb6e74f4747f758d9608d4154ea5f470f6d2beef4004c266`.
All four final-suite manifests, including the accidentally duplicated static
suite, match the delivered runtime byte for byte. No runtime edits followed
these frozen-source simulations.

The three Python regression suites passed **63 tests** (41 autonomy, 13
integration, 9 localisation). The factory preservation check also passed,
including 786 collision shapes and the existing device/geometry contract.
The original manual factory world and controller ownership remain preserved.

## Reproduction

From the repository root, using Webots R2025a and an interpreter with
`requirements.txt` installed:

```text
python scripts/run_inspection_experiments.py --webots D:/Webots/msys64/mingw64/bin/webots.exe --output ../autonomous_validation/frontier_final_static --layouts 0 1 2 --seeds 1 --noise low --speed .25 --spacing 1.2 --limit 900 --wall-timeout 420 --port 1400
python scripts/run_inspection_experiments.py --webots D:/Webots/msys64/mingw64/bin/webots.exe --output ../autonomous_validation/frontier_final_heldout --layouts 2 --seeds 1 --seed-start 1 --noise low --speed .25 --spacing .8 --limit 1200 --wall-timeout 420 --port 1401
python scripts/run_inspection_experiments.py --webots D:/Webots/msys64/mingw64/bin/webots.exe --output ../autonomous_validation/frontier_final_cart --layouts 0 1 2 --seeds 1 --noise low --dynamic --speed .25 --spacing 1.2 --limit 900 --wall-timeout 420 --port 1403
```

Use fresh output directories when repeating these commands. Each pair shares
the frozen map, physical handoff transform, initial samples, noise settings,
candidate set and completion requirements. Return success is independently
checked against physical truth within 0.35 m. Contacts include mapping and
inspection. Controller decisions do not receive truth or actor routes.

The directory named `frontier_final_dynamic` was accidentally launched without
`--dynamic`. Its recorded `dynamic: false` is authoritative: it is a duplicate
static regression and supplies no moving-obstacle evidence. The corrected
moving-cart suite is `frontier_final_cart`, with the original central lane
at y = -1.5 m. No easier passing lane replaces the central stress case.

## Retained unsuccessful approaches

| Experiment | Interpretation |
| --- | --- |
| `reachable_frontier_layout2` | Invalidating disconnected goals without retaining them prematurely exhausted the smaller component; both policies failed. Rejected. |
| `disconnected_rescan_layout2` | A fresh scan reconnected the route and both policies completed. This motivated the measured recovery. |
| `frontier_shelter_static`, `clear_exit_static` | Intermediate static regressions, before the final inspection route correction. |
| `frontier_shelter_dynamic`, `clear_exit_dynamic` | Intermediate moving-cart failures; recorded as failures, not removed from the report. |
| `clear_exit_heldout_layout2` | Seed 1 at 0.8 m spacing: uniform stopped at 2/10 samples; adaptive completed 10/10. This exposed the stale-route corner. |
| `path_projection_static`, `path_projection_dynamic` | Applying route projection to exploration as well regressed layout 2 mapping. The exploration follower change was reverted. |
| `path_projection_heldout` | Both policies completed 10/10 with the inspection correction, but the final experiment repeats it after reverting exploration. |

The final runtime is not identical to these intermediate variants. Byte and AST
logic differences are recorded explicitly in `outcomes.json`. Do not aggregate
their successes as acceptance tests of the delivered implementation.

## Limits

One seed across three layouts plus one additional seed is a targeted regression,
not the proposal's full three-layout, five-seed evaluation. The coarse 1.2 m
sampling grid can finish navigation with zero hotspot recall; completion does
not establish temperature-detection quality or an adaptive efficiency advantage.
Whole-factory mission completion, long-range localisation drift, low shelf
obstacles below the 2D lidar plane, and the full formal evaluation remain open.
