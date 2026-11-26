# Central moving-cart acceptance, 26 November 2026

Six of six current-runtime dynamic missions passed. Each completed all mandatory
sampling cells, recorded zero mapping plus inspection contacts, and returned
within the unchanged 0.35 m physical entrance tolerance. The maximum measured
return error was 0.325928 m. This leaves only about 0.024 m margin in the worst
case; it is a targeted regression result, not a reliability guarantee.

## Failure found and corrected

The [retained baseline](../2026-11-26-dynamic-obstacles-baseline/README.md)
ran main `c4451b4` and passed five of six cases. Layout 2 / adaptive reported
completion at an estimated entrance distance of 0.119106 m, but its physical
return error was 0.357577 m. It correctly failed the independent acceptance.

`InspectionMission.return_radius` now requires an estimated distance below
0.08 m instead of 0.12 m. The stricter stop leaves additional allowance for
localisation error; it does not remove that error. The physical acceptance
remains 0.35 m. Safety inflation, independent driving guard, cart lane, map
resolution, waiting deadlines and sampling requirements were unchanged.

The exact failing physical checkpoint was also rerun with its original world,
frozen map, noise and candidate list. It passed at 0.325928 m, with all 8 stops
and zero contacts. This separates the targeted check from the new paired batch.

## Current-runtime campaign

Windows Webots R2025a, Python 3.13.9. Three compact room/corridor layouts,
seed 0, low noise, 0.1 m union-height navigation maps, required low safety lidar,
0.25 m/s robot speed limit, 1.2 m sampling spacing, no snapped or refinement
points and no en-route sampling. The physical cart patrols at 0.15 m/s along
the central y = -1.5 m lane and yields to a robot ahead. It was removed during
mapping. Each uniform/adaptive pair shares the learned map, full physical
checkpoint transform, noise configuration and exact candidate identities.

| Layout | Policy | Mandatory sampled | Mission time | Mapping + inspection contacts | Physical return error |
| --- | --- | ---: | ---: | ---: | ---: |
| 0 | Uniform | 8/8 | 301.536 s | 0 | 0.145888 m |
| 0 | Adaptive | 8/8 | 395.488 s | 0 | 0.135209 m |
| 1 | Uniform | 11/11 | 329.280 s | 0 | 0.131976 m |
| 1 | Adaptive | 11/11 | 209.632 s | 0 | 0.072102 m |
| 2 | Uniform | 8/8 | 264.768 s | 0 | 0.109757 m |
| 2 | Adaptive | 8/8 | 358.304 s | 0 | 0.325928 m |

All six cart recordings show a patrol span above 2 m, encounters within 0.8 m,
intentional yielding, and actual displacement during commanded movement.
None has a commanded-motion stall longer than 2 s. Cart commands alone and
controller `complete` flags are insufficient to pass the audit.

![Observed physical trajectories](trajectories.png)

Two static checkpoint regressions also passed with the new stop tolerance:

| Original case | Measured stops | Mandatory sampled | Optional abandoned | Contacts | Physical return error |
| --- | ---: | ---: | ---: | ---: | ---: |
| v2_grid / layout 1 seed 4 / uniform | 10 | 10/10 | 0 | 0 | 0.086884 m |
| v2_all_l0s4 / layout 0 seed 4 / uniform | 17 | 9/9 | 3 | 0 | 0.088948 m |

The three optional points in the second case remain explicitly abandoned;
they are not counted as sampled. These probes retain their received frozen
maps and original configurations rather than being remapped to easier scenes.

## Verification and provenance

Run this standard-library-only verifier on Windows or macOS:

```text
python3 scripts/verify_dynamic_acceptance.py --require-pass
```

It checks the evidence digest index and current runtime sources, then independently
recomputes physical return distances, contact totals, mandatory cell identities,
paired world/config equality and cart motion from retained raw observer traces.
It also checks the exact failure and both static checkpoint regressions.
`verification.json` contains the full numerical result. The historical baseline
continues to fail `--require-pass`; it was not overwritten by the successful batch.

All 112 component/regression tests passed: 70 autonomy, 19 navigation,
13 integration and 10 localisation. The new regression requires continued
movement inside the former 12 cm estimated stopping range. Test outputs are
retained as `unit-*.txt`.

The three `nov26_dynamic_return_l*-results.json` files retain original runner
outcomes. Source/runtime manifests and normalized `runtime-source.json` pin
the implementation. The runner runtime fingerprint is
`b9a7e14e80500dd8d82da586fe8f95bd927e6c5ee0e1ca4af179412bc8073961`.
The base was main `c4451b4`; `runtime-change.diff` records the return-only change.
All executed runtime files were compared with their frozen source snapshot
before evidence collection, including the controller implementation behind
the launcher's startup-error wrapper.

Each layout retains its maps, handoff, configuration, worlds, observer checkpoint,
launcher outcomes and complete compressed physical observer traces.
`navigation.jsonl.gz` projects controller records onto commands, poses, encoders
and navigation state; it omits range arrays. `original-recording.json` records
the full local recording's path, size and SHA-256. Full sensor recordings remain
in the local experiment directories. Checkpoint probes retain equivalent
provenance in `provenance.json`.

To rebuild the paired dynamic campaign, choose a new output directory:

```text
python3 scripts/run_inspection_experiments.py --webots /path/to/webots --output /new/output --layouts 0 1 2 --seeds 1 --noise low --speed .25 --spacing 1.2 --dynamic --cart-y -1.5 --limit 1800 --wall-timeout 1800
```

The recorded batch used separate output directories and ports 1562–1564 for
the three layouts. Runtime sources remained unchanged throughout all nine
current-runtime physical runs. Controller decisions used measured sensors,
odometry and estimated poses; ground truth was used only for experimental
restoration, the cart supervisor and offline evaluation.

## Limits

This accepts three compact layouts at one seed with a reciprocally yielding
cart. The planned five-seed study, native macOS dynamic reruns, other moving
obstacle behaviours and whole-factory mission validation remain separate work.
The small worst-case return margin should be watched in those broader runs.
These six runs do not establish a general sampling-policy performance ranking.
