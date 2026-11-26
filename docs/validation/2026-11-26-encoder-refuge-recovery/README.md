# Source-pinned recovery of the two five-seed navigation failures

**12/12 physical replays accepted, zero robot contact events.** This includes
both original failures, eight dynamic controls and two static compatibility
checks. The largest physical return error is 0.222368 m,
below the unchanged strict 0.35 m criterion. The controller stop remains
0.08 m. The original 30-run baseline remains **28/30**, without replacing
its failed observations with successful reruns.

## What changed

The repair starts from main `7d0a5b27a508a188604d2a1ef848fcabd785116e` (the same runtime as `a4d6731`).
Only `integration/pose_pipeline.py` and `integration/inspection.py` change
runtime behaviour; exact tested source copies, a diff and normalised file
hashes are retained here.

1. A histogram correction can put the estimated padded body across unknown
   frozen-map cells while continuous encoder motion remains in known-free
   space. The reported pose can retain that encoder continuation for at most
   **3 s and 0.3 m of accumulated encoder travel**, only while its full padded
   footprint remains known free. A valid measurement pose resumes normal
   reporting immediately. Expiry or an uncertifiable continuation restores
   the original estimate and existing stop checks. The Bayes belief, its
   prediction epoch and the frozen map are not moved or rewritten. The
   `correction_guard` telemetry identifies holds; `held_steps` is cumulative
   across episodes, not the duration of one hold. Filter peak probability
   still describes the filter's posterior, not the temporarily propagated pose.
2. A committed temporary body route previously prevented a reachable refuge
   from being selected until the doorway closed. Retreat now requires both
   sustained circular-route blockage and **two seconds without meaningful
   encoder translation or new turn extent**. Productive motion keeps its route.
   Map corrections and target-distance changes cannot reset this independent
   encoder timer. Existing known-free refuge searches and per-sample backoff
   budgets remain authoritative.
3. Refuge release previously required a circular route that can stay blocked
   even when a rectangular-body manoeuvre is executable. After the existing
   minimum wait, a validated body manoeuvre can satisfy the existing two-second
   clear interval. The body route can be a bounded staging prefix; this is not
   proof of a complete global route to the final target. The logical target,
   remaining required points, live guard and subsequent replanning remain active.

No radius, wall geometry, unknown-space rule, safety sensor requirement,
repeat-reading rule or physical acceptance threshold was relaxed. Ground truth
is used for simulation/evaluation, never passed into these recovery decisions.

## Original failures

| Frozen case | Before | Selected repair | Contacts | Actual return error |
| --- | --- | --- | ---: | ---: |
| Layout 0 / seed 1 / adaptive | incomplete, 8/9 required | complete, 9/9 | 0 | 0.036154 m |
| Layout 0 / seed 3 / uniform | incomplete, 7/8 required | complete, 8/8 | 0 | 0.038076 m |

The second repaired mission takes **767.072 s** and includes substantial
detouring. Completion is established; optimal or consistently efficient
motion is not. A failed run's earlier timeout is not a completed-task time
baseline. A separate faster single-case experiment was not selected without
broader regression coverage.

## Complete validation set

| Case | Required sampled | All sampled | Contacts | Physical entrance error | Mission time |
| --- | ---: | ---: | ---: | ---: | ---: |
| layout_0_seed_0/uniform | 8/8 | 8 | 0 | 0.145888 m | 301.536 s |
| layout_0_seed_0/adaptive | 8/8 | 8 | 0 | 0.025951 m | 433.920 s |
| layout_1_seed_0/uniform | 11/11 | 11 | 0 | 0.131976 m | 329.280 s |
| layout_1_seed_0/adaptive | 11/11 | 11 | 0 | 0.072102 m | 209.632 s |
| layout_2_seed_0/uniform | 8/8 | 8 | 0 | 0.222368 m | 351.968 s |
| layout_2_seed_0/adaptive | 8/8 | 8 | 0 | 0.162489 m | 343.584 s |
| layout_0_seed_1/adaptive | 9/9 | 9 | 0 | 0.036154 m | 248.000 s |
| layout_0_seed_3/uniform | 8/8 | 8 | 0 | 0.038076 m | 767.072 s |
| layout_0_seed_1/uniform | 9/9 | 9 | 0 | 0.097157 m | 349.568 s |
| layout_0_seed_3/adaptive | 8/8 | 8 | 0 | 0.093697 m | 290.592 s |
| static-l0s4-uniform | 9/9 | 18 | 0 | 0.097079 m | 366.912 s |
| static-l1s4-uniform | 10/10 | 10 | 0 | 0.045286 m | 277.056 s |

Dynamic controls reuse the same frozen maps, exact physical world/start pose,
noise, fields, configuration and candidate lists as the original study.
Static checks reuse the earlier supplied frozen checkpoints and settings.
For static layout 0 / seed 4, upstream `bf06f91` had already changed optional
snap filtering before this repair: the old archive has 20 candidates (11
optional), while pre-fix `7d0a5b2` and this repair both generate 18 (9 optional).
**All nine original mandatory grid points are unchanged.** Static acceptance
checks the entire unmodified pre-fix candidate contract as well as the original
mandatory identities. Three old optional points are removed and one is added;
the audit exposes these differences. This is a compatibility check, not an
identical-whole-candidate performance comparison with the older version.

126 controller/localisation and boundary tests pass (112 existing plus 14
new); six portable replay tests and three archive-audit tests also pass.
Sampling checks report zero failures. Software checks do not replace the
physical gates. `verification.json` recomputes all 12 outcomes from retained
physical observations, repeat readings, original required identities, cart
motion and launcher results. `all-outcomes.csv` and `summary.json` expose
every planned outcome. Both inspection and inherited mapping contacts are zero.

## Mac-compatible audit and replay

Audit the committed records with the Python standard library only:

```text
python3 scripts/verify_refuge_recovery.py --require-pass
```

After later runtime changes, add `--historical`; that checks these old records
and reports the runtime mismatch, not the behaviour of the newer code.

With project dependencies and Webots installed, replay an original failure
into a new output directory:

```text
python3 scripts/replay_recovery_checkpoint.py --phase docs/validation/2026-11-26-encoder-refuge-recovery/layout_0_seed_1/adaptive --output /path/to/new/replay --webots /path/to/webots --port 1600
```

For the other failure, use `layout_0_seed_3/uniform`. Use `--prepare-only`
without `--webots` to inspect inputs first. The tool copies the exact maps,
handoff and available perception history, preserves configuration and robot
spawn, and rewrites only the Windows `--load-map` argument to a local path.
It records runtime/map digests and writes `acceptance.json`. A clean Webots
exit alone does not pass: missing/incomplete missions, contacts, required-point
changes, missing repeat readings, unverified cart motion or return errors
outside the physical limit fail. Static archived checkpoints are supported too.
Path spaces and both retained data formats are tested on Windows. This does
not claim native macOS execution or restoration of complete ODE dynamics.

## Retained intermediate experiments

- [Pose guard alone](../2026-11-26-pose-correction-guard/README.md): repairs
  seed 1 adaptive, leaves seed 3 uniform incomplete; fragile-return control passes.
- [Premature refuge selection](../2026-11-26-body-refuge-recovery/README.md):
  repairs seed 3 uniform but loses the guard-only success on seed 1 adaptive.
  Rejected; it preempted productive motion.
- [Additional complete-route exploration](../2026-11-26-complete-refuge-exploration/README.md):
  one successful seed 3 uniform run, without cross-layout regression coverage.
  Unselected and not deployed.

Variants are source-pinned and never pooled. Complete physical truth and
projected navigation are retained. Original failure replays retain complete
controller sensor arrays; successful controls retain the original full-record
path, size and digest locally, as stated in provenance. The file index covers
all retained files except itself and regenerated `verification.json`.

## Remaining scope

Native Mac dynamic execution, a fresh end-to-end 30-outcome mapping/inspection
campaign on this runtime, noise/source-count sweeps, other obstacle behaviours,
whole-factory missions and sampling-efficiency/recall improvements remain
separate work. These selected checkpoint repairs do not establish general
dynamic-obstacle liveness or a sampling-policy advantage.
