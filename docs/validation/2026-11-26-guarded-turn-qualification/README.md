# Guarded planned turns and complete refuge release

**Selected for main: 14/14 fixed-checkpoint physical replays accepted.**
Twelve dynamic and two static runs use one frozen runtime. All required
points were measured, observed mapping/inspection contacts were zero, and
the largest physical return error was **0.249728 m**, below the unchanged
strict 0.35 m acceptance bound. The controller return tolerance stays 0.08 m.
The component gate passed 135 checks on exactly the same source.

This is Windows Webots R2025a checkpoint qualification, not a fresh 30-run
end-to-end study. The previous [fresh campaign](../2026-11-26-repaired-five-seed-dynamic/README.md)
remains **28/30**. Its failed observations have not been replaced by these
successful replays. Full ODE state is not restored by checkpoint replay.
Native Mac, whole-factory and broader noise/efficiency validation remain open.

## Repair

Only `integration/footprint_search.py` and `integration/inspection.py` differ
from main `cb8fa5257e9ab2d6ace4671a678234075d3f5471` at qualification start.
Every other recorded runtime file matches that baseline. Tested source,
normalized SHA-256 hashes, diffs, fixture and component output are retained.

* Compressed in-place turns retain signed angular extent. Safe shortest-angle
  tracking remains preferred. After the existing encoder stagnation gate
  (eight seconds without translation and more than 0.6 rad turn extent), a
  refused opposite-direction shortcut may try the explicitly planned long
  turn. The same live guard and ten full-body map checks must accept it.
  Its direction stays locked until completion or a safety refusal. Legacy
  waypoints without signed metadata cannot invent this fallback.
* Sustained lack of logical target progress (30 seconds without an 0.08 m
  improvement) can request the existing bounded refuge backoff, as can the
  previous encoder-stagnation condition. This prevents repeated turning
  from indefinitely appearing productive.
* Refuge release recertifies a full-body route with fresh observations every
  0.5 seconds. A temporary staging endpoint also needs a live-clear global
  suffix to the original goal. Existing wait/clear intervals and backoff
  budgets remain active.
* Redundant strict/escape footprint queries are collapsed into the equivalent
  single predicate inside/outside the existing 0.6 m escape region.

No robot dimensions, wall geometry, unknown-space rule, safety scan input,
repeat-reading requirement, sampling set or physical acceptance bound was
relaxed. Ground truth remains simulation/evaluation input only.

The fresh campaign's layout 1 seed 3 adaptive case now completes 8/8 required
points with 0 contacts and 0.041625 m return error. Layout 2 seed 2 adaptive
now completes 7/7 with 0 contacts and 0.249728 m return error. Controls include
the two older layout 0 failures and their paired strategies, both policies
on seed 0 in all three layouts, and two static checkpoints.

## All selected outcomes

| Case | Required sampled | Contacts | Physical return error | Mission time |
| --- | ---: | ---: | ---: | ---: |
| checkpoints/static-l0s4-uniform | 9/9 | 0 | 0.097079 m | 366.912 s |
| checkpoints/static-l1s4-uniform | 10/10 | 0 | 0.045286 m | 277.056 s |
| layout_0_seed_0/adaptive | 8/8 | 0 | 0.052534 m | 366.592 s |
| layout_0_seed_0/uniform | 8/8 | 0 | 0.145888 m | 301.536 s |
| layout_0_seed_1/adaptive | 9/9 | 0 | 0.036154 m | 248.000 s |
| layout_0_seed_1/uniform | 9/9 | 0 | 0.087539 m | 408.896 s |
| layout_0_seed_3/adaptive | 8/8 | 0 | 0.053152 m | 397.792 s |
| layout_0_seed_3/uniform | 8/8 | 0 | 0.154591 m | 376.832 s |
| layout_1_seed_0/adaptive | 11/11 | 0 | 0.072102 m | 209.632 s |
| layout_1_seed_0/uniform | 11/11 | 0 | 0.131976 m | 329.280 s |
| layout_1_seed_3/adaptive | 8/8 | 0 | 0.041625 m | 577.376 s |
| layout_2_seed_0/adaptive | 8/8 | 0 | 0.125502 m | 373.760 s |
| layout_2_seed_0/uniform | 8/8 | 0 | 0.110574 m | 354.912 s |
| layout_2_seed_2/adaptive | 7/7 | 0 | 0.249728 m | 681.248 s |

Mapping traces are inherited, byte-identical checkpoint evidence; mapping
was not rerun in these trials. Static layout 0 uses the existing pre-fix
18-candidate contract while preserving every original mandatory point;
it is compatibility evidence, not a whole-candidate comparison with an
older 20-candidate archive.

## Unselected intermediate

The stagnation-gated turn fix alone is retained separately under
`intermediate/`: layout 1 seed 3 adaptive still fails at 6/8 with
`dynamic_obstacle_timeout` and a final entrance distance of 1.301006 m;
layout 2 seed 2 adaptive passes 7/7 with a 0.126698 m return error. It is
not the selected runtime, and its two outcomes are excluded from 14/14.
Earlier rejected prototypes and the unchanged-source timeout remain in
the historical [investigation](../2026-11-26-planned-turn-investigation/README.md).
That report records its then-pending candidates; this report records their
subsequent combined qualification and selection without rewriting history.

## Independent audit and replay

```text
python3 scripts/verify_guarded_turn_qualification.py --require-pass
python3 scripts/test_guarded_turn.py
python3 scripts/test_recovery_replay.py
```

The verifier rechecks the complete retained inventory, component counts,
runtime identity, original map/config/noise/field/world/start pose, required
sampling contract, full physical observer traces, actor encounter and return
distance. It recomputes mission acceptance instead of trusting the launcher.
Use `--historical` only after the runtime has subsequently changed.

Complete sensor recordings are retained for both newly repaired failures.
All runs retain complete physical truth and projected navigation. Per-run
provenance gives the original full recording's local path, bytes and SHA-256;
the remaining full sensor recordings are not bundled. Absolute paths in
metadata are historical provenance, not portable replay dependencies.
Prepare new trials from the original phases in `manifest.json` using
`scripts/replay_recovery_checkpoint.py`; its only world rewrite is the saved
map reference. Retained paired contracts supply required identities only,
never measurements or completion state.

Post-install verification passed **157 tests**: the same 135 component checks,
14 portable replay checks, three mandatory-point audit checks and five
logical-progress/refuge-certification boundary checks. Output is retained in
`post-install-checks/`; the original 135-check physical-source gate is unchanged.
