# Planned long-turn investigation and isolated recovery trials

The official fresh campaign remains **28/30 accepted**. No failed outcome is
replaced. No candidate in this directory is deployed as the main runtime.

## Completed physical followups

| Frozen checkpoint | Source | Outcome | Observed contacts | Physical return |
| --- | --- | --- | ---: | ---: |
| Layout 2 / seed 2 / adaptive | unchanged selected runtime | wall timeout, no mission result | 0 | 1.185490 m |
| Layout 1 / seed 3 / adaptive | separate complete-refuge prototype | complete, 8/8 required | 0 | 0.041625 m |

Both use the original fields, noise, learned maps, restored physical checkpoint,
1790 s mission timeout, 1800 s wall timeout, 0.08 m controller stop and strict
physical return below 0.35 m. Exact configurations and worlds are retained;
only the saved-map filesystem reference is rewritten for the isolated project.
Pose restoration does not restore complete ODE dynamics.

The first retry again reached the wall timeout while returning. A lighter
machine load alone did not resolve that observed failure; this does not rule
out timing effects. Its missing mission is not treated as successful sampling.
Physical records show zero observed contacts, not a completed mission.

The second uses the separately retained `complete_refuge` source (only
`integration/inspection.py` differs from the selected baseline). It adds a
30 s logical-target progress condition to refuge selection and recertifies the
body route plus a live-clear suffix before release. It took 577.376 s.
This one success is not cross-layout regression coverage or a deployed fix.

## Recorded-input cause

At simulation time 867.232 s in the unchanged-source retry,
the body search finds a route whose first compressed turn represents a planned
counterclockwise rotation of approximately 225 degrees. The follower wraps its
target angle and attempts the opposite, clockwise 135-degree shortcut. The
unchanged full-body map check rejects that first command. Repeating the search
can therefore rediscover a route that cannot be executed by shortest-angle
tracking. `recorded-input.json` contains the estimated pose, frozen map,
observed ranges and legacy route; no simulator pose is used to choose commands.
`first-command-diagnosis.json` identifies the original refusal.

This establishes a planner/follower disagreement on this input. It does not
by itself prove that changing commands completes the whole physical mission.

## Rejected candidates

- Capping every compressed turn at 90 degrees fixed this first command but
  failed the unchanged 40 s recorded arc-escape regression (0.728938 m left,
  acceptance below 0.12 m). Its two early physical launches were stopped after
  the component failure. They are not accepted physical trials.
- An eager guarded long-turn fallback also failed that arc regression
  (0.709886 m left). Neither candidate is selected. Exact source and failing
  test outputs are retained under `rejected/`.

## Gated candidates: physical results pending

The revised candidate preserves safe shortest turns and records the signed
extent of merged turns. It may try the planned direction only when inspection
has measured more than 8 s without encoder translation and more than 0.6 rad
of turn extent, and the usual shortest command has failed. The alternative
must pass the same live guard and ten full-body map samples. The chosen
direction is retained until that waypoint finishes or a safety check refuses
it; missing signed metadata never invents a long turn. Unknown map space still
refuses motion. Original reverse and straight-waypoint behaviour is retained.

The baseline candidate and its combination with the complete-refuge change
each pass the same **135 component checks**: 70 autonomy, 19 navigation,
13 integration, 10 localisation, 7 correction-boundary, 7 refuge and 9 new
guarded-turn checks. This includes the original 40 s arc test and productive
motion gating. Test reuse is explicit; these are not 270 distinct scenarios.
The frozen runtime hashes and exact changed source files are provided for
each variant. Their physical trials are still pending in this report snapshot;
no results from different variants are pooled.

`candidate/` is the stagnation-gated turn change on the selected baseline.
`combined-candidate/` additionally carries the complete-refuge change. Only
`integration/footprint_search.py` and `integration/inspection.py` differ from
the baseline in each. Future physical results must identify their exact hash
set and retain every failed run before selecting a runtime for main.

## Equivalent map-query optimization

The candidates also remove a repeated identical footprint query. Within the
existing 0.6 m occupied-margin escape region, the escaped check remains; outside
it, a strict known-free footprint is required. Strict free space already
implies the escaped check, so querying both does not change the predicate.
No radius, margin, map cell, unknown-space rule or guard threshold is relaxed.

On the one recorded input before changing turn behaviour, the search returns
the identical 25-point route. Map queries fall from
23645 to 11856.
One timing observation is 0.711441 s versus
0.530896 s. This is a local profile, not a
general mission-speed guarantee or a new physical acceptance result.

## Audit and remaining work

```text
python3 scripts/verify_planned_turn_investigation.py
```

The standard-library audit checks retained bytes, source pinning, unchanged
inputs and the two completed physical outcomes. Its success means this mixed
success/failure investigation is reproduced; it does not mean both missions
passed or a candidate is ready for deployment. After later runtime changes,
add `--historical` to audit old evidence. Candidate component tests require
project dependencies; full source snapshots remain in the local experiment
directories named in provenance.

Pending: finish the source-pinned candidate trials, run broader paired and
static regressions on any selected source, then update main if qualified.
Native Mac execution, full-factory missions and broader sampling/noise/obstacle
studies remain separate. The original 28/30 report stays unchanged.
