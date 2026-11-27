# Five-seed central moving-cart study

## Scope and provenance

Windows Webots R2025a, Python 3.13.9. The runtime was frozen at main
`a4d673115abbb1a8cabeb523986a91552f2f2030`, including the previously tightened
0.08 m controller return tolerance. The physical return criterion remains
**strictly less than 0.35 m**. No navigation or localisation runtime was
modified while collecting this baseline.
[The environment record](environment.json) includes the numerical library
versions used for collection and report generation.

The runtime implementation fingerprint reported by every runner is
`5b98070bad429f931ac8b9e9fb8503b1676fc80074bcbac708da98fb1d6f3a6f`.
`runtime-source.json` provides platform-normalised hashes of each runtime
file. Original source/runtime manifests and runner reports are retained for
each layout. The archive is byte-indexed; `.gitattributes` prevents checkout
line-ending conversion from changing evidence bytes.

This is a compact room/corridor study, **not whole-factory certification or
native macOS validation**. The three independent layout runners operated
concurrently on separate ports. Within each runner, mapping precedes the two
inspection policies, and each policy runs in its own Webots process.
Only low noise and two heat sources are covered here. Noise-level,
source-count and other moving-obstacle behaviour sweeps remain separate work.

## Fixed protocol

- Three layouts, seeds 0 through 4, uniform and adaptive: 15 pairs / 30
  planned policy outcomes. Failed launches, mappings and missions remain in
  the denominator.
- Low odometry/lidar noise, 0.1 m map cells, 0.32 m exploration and inspection
  circular radius, 0.25 m/s requested speed, 1.2 m grid spacing, three repeat
  temperature readings, safety lidar required.
- No optional snapped points, refinement rounds or en-route measurements.
- One frozen learned map and matching mapped/physical starting pose per
  pair. Both policies receive the same candidate list, field and noise seed.
  Restoring a pose does not restore the complete simulator dynamics state.
- Two Gaussian heat sources randomised per seed over the generator domain
  `[-2.9, 2.9] x [-2.4, 2.4]` m. This domain includes room and corridor areas.
  The same seed's field is reused across layouts. Two sources do not imply
  two distinct above-threshold accessible regions: sources can merge or
  overlap obstacles.
- Mapping has no cart. Inspection adds a physical cart travelling at
  0.15 m/s on the central corridor lane, y = -1.5 m. The actor yields near
  the robot. This tests moving-cart encounters with reciprocal yielding,
  not a non-cooperative adversarial obstacle.
- Mission limit 1790 s; each phase launcher wall timeout 1800 s. Slow runs
  retain the same limits and are not replaced with easier seeds.

## Results

**28/30 independently accepted; 28/30 controller-complete.**
Both policies passed in 13/15 pairs.
No failed outcome is removed or replaced.

| Layout | Seed | Strategy | State / reason | Mandatory sampled | Final entrance distance |
| --- | --- | --- | --- | --- | ---: |
| 0 | 1 | adaptive | incomplete / dynamic_obstacle_timeout | 8/9 | 0.980077 m |
| 0 | 3 | uniform | incomplete / dynamic_obstacle_timeout | 7/8 | 1.381084 m |

Observed contact events: 0 during mapping and 0 during inspection.
Inspection outcomes without a physical contact record: 0 (not interpreted as zero contacts).
Maximum final entrance distance among controller-complete runs: 0.325928 m.
Controller-complete runs failing the physical return criterion: 0.

The four retained physical-acceptance audit tests pass. The baseline runtime also passed
112 component tests (70 autonomy, 19 navigation, 13 integration, 10 localisation), plus
the sampling checks (zero reported failures). These checks do not override
the failed physical missions. Native Mac and whole-factory dynamic validation remain pending.

[The outcomes CSV](all-outcomes.csv) retains every planned policy outcome. [The audit](verification.json)
recomputes physical acceptance from observer traces, mandatory sample target
identities, launch status and actor motion. [The summary](summary.json) uses only pairs
where **both** policies physically passed for paired time/distance and
runner-reported thermal comparisons; the selection count is explicit.
These are descriptive comparisons, not population-level significance tests.
Across the 13 shared accepted pairs, mean mission time was 344.9 s for
uniform and 398.8 s for adaptive (adaptive minus uniform: +53.9 s). Mean
runner-reported final hotspot recall was 57.7% for both. Adaptive was slower
on average in this retained subset; these data do not establish an adaptive
efficiency advantage.
Passing this navigation/physical gate does not mean every hotspot was found;
hotspot recall is a separate research outcome and is not forced to 100%.

The name `true_return_error_m` in the machine report is also populated for
incomplete missions. For those runs it means **final distance from the
entrance**, not the error of a successful return. Failure checks can overlap.
Thermal recall, false positives, localisation RMSE and room accuracy prefixed
`runner_` are copied from the experiment evaluator; the archive verifier
does not independently recompute those metrics.

![All planned outcomes and final physical distances](outcomes.png)

## Failure analysis and rejected experiment

- [Layout 0 / seed 1 / adaptive](layout_0_seed_1/adaptive/diagnosis.md):
  incomplete after 8/9 mandatory points. A recorded estimated-pose shift
  leaves the padded body over uncertain map cells. Existing known-free and
  reverse-clearance requirements refuse an uncertified escape.
- [Layout 0 / seed 3 / uniform](layout_0_seed_3/uniform/diagnosis.md):
  incomplete after 7/8 mandatory points. The body is within known-free map
  cells, but live circular escape/holding searches have no route. This is
  distinct from the uncertain-map overlap above.
- `rejected-proactive-refuge/` is a separate exact-checkpoint prototype
  experiment, excluded from the baseline denominator. It prioritised an
  existing holding route earlier. Seventy autonomy tests and three
  recording-based checks passed, but physical replay ended
  `incomplete / holding_route_timeout`, with only 7/9 points and zero
  contacts. **It was rejected and is not deployed in main.** Source, diff,
  configuration, test logs and physical evidence are retained for review.

Offline feasibility reconstruction establishes recorded planner decisions;
it neither proves that every physical trajectory is impossible nor
demonstrates a successful recovery. Recovery and the underlying localisation
behaviour remain work to resolve, followed by new physical validation.

## Reproduce and verify

With the project dependencies and Webots installed, run the frozen runtime
for layout 0 as below, then repeat with layouts 1 and 2, distinct output
directories and ports 1571 and 1572 if concurrent:

```text
python3 scripts/run_inspection_experiments.py --webots /path/to/webots --output /path/to/run_0 --layouts 0 --seeds 5 --seed-start 0 --noise low --speed .25 --spacing 1.2 --dynamic --cart-y -1.5 --random-hotspots --limit 1800 --wall-timeout 1800 --port 1570
```

The committed archive can be checked without Webots or numerical packages:

```text
python3 scripts/test_dynamic_study_audit.py
python3 scripts/verify_dynamic_study.py
python3 scripts/verify_dynamic_study.py --require-pass
```

The final command deliberately returns nonzero when any real mission fails.
Use `--historical` to validate archived evidence if current runtime hashes
have changed; that reports `runtime_matches_current: false`. For recorded
planner diagnosis use `scripts/diagnose_dynamic_study_case.py` with project
dependencies and a checkout matching the archived runtime.

Complete physical observer traces and projected navigation records are
retained. Baseline failures also retain full sensor-array controller
recordings. Successful runs and the rejected prototype retain the original
full recording's local path, size and digest; those full arrays are not all
included in Git. `evidence-index.json` covers retained files, excluding
itself and the regenerated `verification.json` to avoid circular hashing.
