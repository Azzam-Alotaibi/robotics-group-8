# Inspection guard feedback and turning regressions — 25 November 2026

Runtime fix: `730e523`, based on main `8858241`. Tests and retained evidence are committed alongside this report.

## Failure and repair

The supplied `nav_fail.zip` contains Mac recordings and source snapshots. Its complete inspection outcomes include six failed policies: layout 1 seed 4 grid uniform/adaptive; layout 2 seed 3 grid uniform; layout 0 seed 0 with sampling options uniform; layout 0 seed 4 with sampling options uniform; and layout 2 seed 3 with sampling options uniform. Layout 2 seed 4 grid uniform is retained as a successful control.

A drive veto set `mission.guard_blocked`, but an idle replan did not clear it. The mission then removed otherwise available paths and stopped proposing movement. Because the guard returns `idle` for a stopped command, the state could never clear. On the supplied layout 2 seed 3 options recording, the supplied replay loop reproduces `dynamic_obstacle_timeout` at 156.576 s and a 60.672 s idle-veto latch.

`InspectionMission.update()` now consumes feedback once. It still uses that feedback to mark the previous target and request a body route, but a subsequent idle replan is not permanently blocked. The controller and the teammate's original replay loop both use this fix without modifying their flag-setting code. Newly proposed motion is still checked against primary LiDAR, all sonar observations and the low scan. The guard, physical footprint, 0.32 m global radius, sensor mounts and world geometry are unchanged.

A veto-induced wait is distinguished from waiting for an observed obstacle, so alternating veto/idle retries cannot keep resetting the navigation progress deadline. Repeated genuine vetoes and blocked candidates remain bounded and never count as samples.

The guard-consumption-only intermediate run exposed a second problem: layout 1 seed 4 adaptive reached 9/10 grid points, then alternated guard-safe left/right global turns without translating. A full-body route exists in that exact measured frame. Inspection now requests a committed body route after eight seconds without meaningful encoder translation and more than 0.6 rad turn extent. It does not defer the current measurement just because the global steering target oscillated. Existing encoder progress and collision checks remain authoritative. `scripts/fixtures/inspection_turn_oscillation.json` retains this frame without simulator truth; a regression test requires a positive, guard-safe escape command.

## Final physical checkpoint reruns

All reruns use the supplied frozen maps and exact physical checkpoint transforms, original inspection/noise/field configuration and original world geometry. Only the load-map filesystem path is changed for Windows. There is no remapping, wall deletion, collision-margin reduction, or change to mandatory sampling points. The source fingerprints are checked for every copied runtime module and the executed controller implementation.

The received Mac `inspection.py` additionally changes optional snapped-target selection using `near_small_obstacles()`. That change is absent from main `8858241`; the controller implementation and other non-test runtime modules match the baseline. The seven main-runtime reruns retain main's selector, so their optional snapped/refinement targets may differ from the Mac outcomes. Mandatory grid points are unchanged. They establish navigation safety and completion, not a controlled before/after comparison of sampling efficiency. The received file and the isolated compatibility variant are retained; the unmerged selector change is not silently added to main.

The three isolated Mac-selector compatibility reruns also pass with the same navigation fix and **identical initial candidate cell lists** to the received Mac runs. This does not merge that selector into main.

| Mac sampling variant | Final | Stops | Mandatory | Optional abandoned | Contacts | True return error |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `v2_all/layout_0_seed_0/uniform` | complete | 12 | 11/11 | 0 | 0 | 0.088 m |
| `v2_all_l0s4/layout_0_seed_4/uniform` | complete | 18 | 9/9 | 0 | 0 | 0.128 m |
| `v2_all_l12/layout_2_seed_3/uniform` | complete | 13 | 7/7 | 2 | 0 | 0.118 m |

Platform: Windows, Webots R2025a, Python 3.13.9; numerical worker thread counts are one. These reruns test the Mac-supplied maps and checkpoints on Windows; they do not certify an identical Mac trajectory or replace the full formal experiment matrix. Truth is used only for checkpoint restoration and offline contact/return evaluation.

| Case | Original outcome | Final | Stops | Mandatory | Optional abandoned | Contacts | True return error |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| `v2_all/layout_0_seed_0/uniform` | no_navigation_progress | complete | 14 | 11/11 | 3 | 0 | 0.119 m |
| `v2_all_l0s4/layout_0_seed_4/uniform` | dynamic_obstacle_timeout | complete | 17 | 9/9 | 3 | 0 | 0.133 m |
| `v2_all_l12/layout_2_seed_3/uniform` | dynamic_obstacle_timeout | complete | 12 | 7/7 | 2 | 0 | 0.142 m |
| `v2_grid/layout_1_seed_4/adaptive` | dynamic_obstacle_timeout | complete | 10 | 10/10 | 0 | 0 | 0.070 m |
| `v2_grid/layout_1_seed_4/uniform` | dynamic_obstacle_timeout | complete | 10 | 10/10 | 0 | 0 | 0.123 m |
| `v2_grid/layout_2_seed_3/uniform` | dynamic_obstacle_timeout | complete | 7 | 7/7 | 0 | 0 | 0.144 m |
| `v2_grid/layout_2_seed_4/uniform` | complete | complete | 7 | 7/7 | 0 | 0 | 0.036 m |

All seven final runtime reruns passed. Maximum independently recomputed true return error: **0.144442 m**; inspection contacts: **0**.

A successful row requires mission completion, all mandatory grid cell identities sampled, zero inspection contacts, and true entrance error below the existing 0.35 m evaluation threshold. Optional snapped/refinement targets may be abandoned under their existing budgets; those counts are reported separately and are not counted as completed measurements. Original mapping contacts are reported separately because these are inspection-only checkpoint reruns.

## Replay and component checks

111 component tests pass: 19 navigation regressions, 69 autonomy tests, 13 integration tests and 10 localisation tests. Unit output is retained beside this report.

The replay is adapted from the teammate-supplied script. It retains the original loop and adds gzip support, a JSON report and an idle-latch assertion. It approximates measured braking velocity using the previous guarded command, as the supplied script did; the real controller uses encoder-derived velocity. The first command divergence is reported. Once commands differ, recorded poses still follow the failed original trajectory. Consequently a fixed replay can later report `no_navigation_progress` against the old stationary poses: that is not evidence that the new physical trajectory failed. Physical completion is established by the separate checkpoint reruns above, not by the replay terminal state.

From the repository root:

```text
python scripts/replay_guard_latch.py docs/validation/2026-11-25-guard-feedback/recordings/v2_all_l12/layout_2_seed_3 uniform --code . --assert-no-idle-latch --json replay.json
python scripts/replay_guard_latch.py docs/validation/2026-11-25-guard-feedback/recordings/v2_grid/layout_1_seed_4 uniform --code . --assert-no-idle-latch
python scripts/test_navigation_regressions.py
python scripts/test_autonomy.py
python scripts/test_integration.py
python scripts/test_localisation.py
python scripts/verify_guard_feedback_evidence.py
```

To compare with main before the fix, point `--code` at a separate checkout of `8858241`. To reproduce the exact received Mac snapshot, replace only that isolated checkout's `integration/inspection.py` with `received-mac-inspection.py`; this retains the Mac-only optional sampling selector used for the `replay-before` reports. The two retained full observation recordings, maps and configuration reproduce the replay without requiring the original archive. Always specify `--code` for these trimmed recordings: they do not include a runtime source snapshot. `--assert-no-idle-latch` must fail on an idle-veto duration over one second; it is not a whole-mission acceptance flag.

## Evidence

- `input-provenance.json`: byte size and SHA-256 of the received ZIP and replay script.
- `runtime-source.json`: normalized source hashes for the runtime used by all seven final reruns.
- `physical-results.json` / `.csv`: per-policy outcome, mandatory coverage, optional abandonment, contact counts, true return error and source identity.
- `physical/`: mission result, unchanged map, handoff, physical checkpoint, exact world/config, compressed ground-truth and navigation traces, and verification for each final run.
- `recordings/`: complete original observation logs for the two replay examples, compressed losslessly, with maps and inspection settings.
- `replay-before-*.json` / `replay-after-*.json`: retained before/after stale-feedback results, including replay limitations and divergence times.

Earlier local directories named `nov25_probe_once` and `nov25_final` are intermediate investigations, not final acceptance. In particular their adaptive/no-progress and optional-point failures are not silently counted as passing. Only the source-matched `nov25_release` outcomes in this report count towards final physical acceptance.

`compatibility-results.json` and `compatibility/` retain the three additional Mac-selector runs. `compatibility-runtime-inspection.py` retains the executed isolated variant; its navigation `update()` is AST-identical to main and its two optional-selector methods are AST-identical to `received-mac-inspection.py`.
