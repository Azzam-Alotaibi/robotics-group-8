# Lateral refuge entry and measured route release

This follows `3f712cb`. The scope is compact Webots fixtures with measured
sensor inputs. A side-refuge implementation is not acceptance evidence that
dynamic avoidance or whole-factory autonomy has been completed.

## Observations and change

Recorded failures showed longitudinal retreats followed by another yielding
stop. At the recorded layout-0 junction, the old requirement for 0.25 m more
static clearance rejected every nearby open-bay candidate. A safe side room
can be narrower than the junction itself. This explains a rejected option,
but does not establish that changing the criterion alone resolves the mission.

The planner now also considers side refuges at least 0.8 m transverse to the
bearing of the nearest observed live hit. They must satisfy the existing
inflated-free destination, increased live separation, known-free route and
bounded search/path limits. The direction is sensor-derived; no actor path or
world pose is read by the controller. These candidates can be selected after
0.5 s of route blockage. Longitudinal retreats retain their original timing
and proximity conditions. The driving guard remains active at every step.

The original fixed three-second holding pause also allowed departure while
the route was still blocked. Departure now requires at least three seconds
stopped and two continuous seconds with a live-clear route to the retained
target. Persistent blockage has a `holding_route_timeout` deadline, preserving
all outstanding samples. This is measured-route hysteresis, not prediction of
future obstacle motion.

## Verification

The regression suites passed **66 tests**: 44 autonomy, 13 integration and 9
localisation. Added checks cover an equal-width side refuge, delayed departure
until sustained route clearance, and a permanently blocked refuge's failure
deadline. The factory preservation check passed with 786 collision shapes.

| Final-source suite | Complete with verified return | Incomplete | Skipped |
| --- | ---: | ---: | ---: |
| Static, three layouts, seed 0 | 6 | 0 | 0 |
| Static, layout 2, additional seed 1 | 2 | 0 | 0 |
| Moving cart, three layouts, seed 0 | 0 | 6 | 0 |

All eight static missions completed their unchanged candidate sets and returned
within the fixed physical tolerance, with zero mapping plus inspection contacts.
This preserves the previous static regression result. It does not establish
better inspection efficiency or better hotspot detection.

All six moving-cart runs still ended with `dynamic_obstacle_timeout`, with
zero contacts and all outstanding candidates retained. Both strategies visited
5/7, 2/4 and 3/5 candidates in layouts 0, 1 and 2 respectively: the same final
sample counts as `3f712cb`. Side selections were actually executed (6/6, 1/1
and 5/3 for uniform/adaptive), but neither completion nor efficiency improvement
has been established. Longer detours must not be presented as success.
Every actor passed physical patrol and commanded-displacement audits. These
are genuine moving-cart failures, not stationary-obstacle successes.

The three final suites match the delivered runtime byte for byte, with runtime
fingerprint `79d57953de99c3e7e55f36a877523b0482e1db68e14593590ace4887a9c3dce4`.
The change remains experimental; dynamic-obstacle acceptance is still failed.

## Experiment provenance

- `lateral_refuge_cart` and `lateral_refuge_static`: side candidates with the
  original close-obstacle timing and fixed holding pause.
- `early_lateral_cart`: earlier side entry, still with fixed release. Both
  layout-0 policies stopped at 3 samples; this was not a successful fix.
- `clear_release_cart`, `clear_release_static`, `clear_release_heldout`: final
  implementation, with measured clear-route release. Their runtime manifests
  must match the delivered code. Intermediate variants differ explicitly in
  `outcomes.json` and must not be aggregated as final-code acceptance tests.

All dynamic tests retain the central y = -1.5 m cart route, low sensor noise,
0.25 m/s configured robot speed and 1.2 m candidate spacing. Static tests use
layouts 0/1/2 at seed 0; the additional static check uses layout 2, seed 1 and
0.8 m spacing. Each pair independently restarts from the same learned map and
physical checkpoint and retains the same candidate set and sampling rule.
Returns use a fixed 0.35 m physical-truth tolerance; contact counts include
mapping and inspection. Truth remains unavailable to controller decisions.

Reproduce using `scripts/run_inspection_experiments.py` with the corresponding
layout/seed/spacing above and `--dynamic` for cart tests, then run
`scripts/report_inspection_experiments.py` on each `results.json`. Use fresh
output directories and separate Webots ports for concurrent runs.

The experiment directories include raw outcomes, CSV, charts, mapping summaries
and source/runtime hashes. The previous report's results describe its own
frozen implementation and are not rerun or overwritten here.

## Remaining work

A route clear in the latest scans can become blocked during the approach.
This implementation does not estimate obstacle velocity or predict a passage
window. Repeated reciprocal yielding still requires simulation acceptance,
including every failed policy. Navigation completion also does not establish
hotspot recall; coarse sampling can miss a true hotspot. Whole-factory mission
completion, long-range localisation, low shelf-board perception and the full
three-layout/five-seed paired evaluation remain unverified.
