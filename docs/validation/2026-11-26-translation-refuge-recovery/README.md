# Productive-translation protection for refuge recovery

The 30-second logical-goal timeout could abandon a valid detour while the
body was still translating. Recovery now also requires the existing two-second
encoder translation-stagnation condition before this logical timeout requests
a retreat. The independent encoder-stall recovery, safety guards, full-body
checks, mission budgets, sampling requirements and return tolerances are unchanged.
The only runtime change from 4ce0b71 is integration/inspection.py.

## Physical controls and independent fresh campaign

Four frozen-checkpoint controls passed: layout 1 seed 1 uniform, layout 1 seed 3
adaptive and two static regressions (layout 0 seed 4 and layout 1 seed 4).
All mandatory points were sampled, physical contacts were zero, and true return
errors were respectively 0.194878 m, 0.055068 m, 0.097079 m and 0.045286 m.
Worlds, field/noise configuration, checkpoint inputs and full candidate lists
are checked against the original controls. These replays do not replace any
formal campaign outcome or add to its denominator.

The separate fresh [three-layout, five-seed campaign](../2026-11-26-translation-five-seed-dynamic/README.md)
passed 30/30 planned policy runs after 15 fresh mappings. Both policies share
each learned map and checkpoint. Every mandatory sample and repeat passed,
there were zero observed physical contacts, and maximum true return error was
0.302118 m (gate: strictly below 0.35 m). No outcome is replaced by a retry.
The immediately preceding main-source campaign passed only 28/30; its layout 1
seed 1 uniform dynamic timeout and layout 2 seed 4 adaptive holding-route
timeout remain in the [unchanged-source report](../2026-11-26-guarded-five-seed-dynamic/README.md).
Both cases pass in the independent fresh candidate campaign.

## Diagnosis and source pinning

The retained unchanged-source layout 1 seed 1 run failed at 8/10 mandatory
points. Its map, handoff, world and candidate list match the successful physical
control. Projected telemetry shows a retreat at 282.912 s while its last
recorded translation progress was only 0.128 s old. The sampled motion
comparison is diagnostic evidence, not an exact replay of every controller
step or proof of every prior failure's cause.

The frozen physical-trial source passed 142 component checks. After installing
that exact runtime, all 175 component, portable replay, audit and launcher tests
passed. Runtime hashes, before/after source, test logs, original mandatory
contracts and complete physical traces are retained. Dynamic controls also
retain full compressed controller recordings. Static controls retain projected
navigation and full physical traces; provenance records full recording hashes
and local paths without claiming those full sensor streams are archived.

```text
python scripts/verify_translation_refuge_recovery.py --require-pass
python scripts/verify_dynamic_study.py --evidence docs/validation/2026-11-26-translation-five-seed-dynamic --require-pass
```

Add --historical after later runtime changes. This is Windows Webots R2025a
compact-layout acceptance with low noise and a central moving cart. It does
not certify native Mac behaviour, whole-factory missions, arbitrary moving
obstacles, noise sweeps or a general sampling advantage. Ground truth remains
simulation/evaluation input, never a navigation decision input.
