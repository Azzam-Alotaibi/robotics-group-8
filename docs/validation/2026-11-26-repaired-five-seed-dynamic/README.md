# Fresh five-seed campaign on the repaired navigation runtime

**28/30 independently accepted; 28/30 controller-complete.**
Both policies pass in 13/15 pairs.

## Source and protocol

Source frozen at main `10d47198eaed2b1454e31aa4dabd71be09f3f718`, with bounded pose corrections and encoder-guarded refuge recovery.
The runtime hashes exactly match the selected 12-checkpoint recovery report. No runtime changes were made during collection.
Runner runtime fingerprint: `dab60fe933ad83e92a29d6fabf7a4301b44baf945adf215fa1dc15d712c2a1de`.

Windows Webots R2025a, Python 3.13.9; numerical library versions are in `environment.json`.
Three separate layout runners, seeds 0 through 4, uniform and adaptive: 15 fresh mapping runs and 30 planned inspections.
Every pair learns a new map without the cart. Its two policies share the learned map, physical checkpoint, field, noise seed and candidate list.
This restores a pose, not the complete ODE dynamics state. The study is separate from the earlier 28/30 campaign and the 12 selected checkpoint replays.
All failures, launch problems and mapping failures remain in the denominator. No easier seeds or successful replacements are substituted.
Before this official campaign, an input-check batch used the wrong runner argument: it generated a 1780 s mission timeout instead of 1790 s. All three runner trees were stopped before any pair was reported.
Those mismatched input checks are separately retained under `excluded-input-check/` (worlds, configurations, available mission results and local raw paths); they are not outcomes in this protocol. `preflight-protocol.json` verifies the corrected campaign settings against the original baseline.

Unchanged settings: low odometry/lidar noise, 0.1 m map cells, 0.32 m circular radius, 0.25 m/s speed, 1.2 m candidate spacing, three repeat readings, safety lidar required.
No optional snapped points, refinement or en-route readings. Two Gaussian heat sources vary with seed; their generator domain includes room and corridor space.
Sources may overlap or merge above threshold; two sources need not mean two accessible hotspot regions.
Inspection adds a physical cart travelling at 0.15 m/s on y = -1.5 m, with reciprocal yielding near the robot.
Mission timeout 1790 s, observer simulation limit 1800 s and wall timeout 1800 s per phase. The runner argument is `--limit 1800`, which reserves the final 10 s for shutdown. Acceptance requires every mandatory point, valid repeated readings, zero contacts, verified cart motion/encounters and physical return strictly below 0.35 m.
The controller return tolerance remains 0.08 m. Ground truth is used only for simulation, checkpoint restoration and evaluation.

## All planned outcomes

| Layout | Seed | Policy | State | Accepted | Required sampled | Physical return |
| --- | --- | --- | --- | --- | ---: | ---: |
| 0 | 0 | uniform | complete | True | 8/8 | 0.145888 m |
| 0 | 0 | adaptive | complete | True | 8/8 | 0.025951 m |
| 0 | 1 | uniform | complete | True | 9/9 | 0.097157 m |
| 0 | 1 | adaptive | complete | True | 9/9 | 0.036154 m |
| 0 | 2 | uniform | complete | True | 9/9 | 0.077298 m |
| 0 | 2 | adaptive | complete | True | 9/9 | 0.155722 m |
| 0 | 3 | uniform | complete | True | 8/8 | 0.038076 m |
| 0 | 3 | adaptive | complete | True | 8/8 | 0.093697 m |
| 0 | 4 | uniform | complete | True | 8/8 | 0.120445 m |
| 0 | 4 | adaptive | complete | True | 8/8 | 0.083162 m |
| 1 | 0 | uniform | complete | True | 11/11 | 0.131976 m |
| 1 | 0 | adaptive | complete | True | 11/11 | 0.072102 m |
| 1 | 1 | uniform | complete | True | 10/10 | 0.075285 m |
| 1 | 1 | adaptive | complete | True | 10/10 | 0.196301 m |
| 1 | 2 | uniform | complete | True | 9/9 | 0.129715 m |
| 1 | 2 | adaptive | complete | True | 9/9 | 0.164313 m |
| 1 | 3 | uniform | complete | True | 8/8 | 0.110749 m |
| 1 | 3 | adaptive | incomplete | False | 6/8 | 1.301006 m |
| 1 | 4 | uniform | complete | True | 9/9 | 0.195095 m |
| 1 | 4 | adaptive | complete | True | 9/9 | 0.131170 m |
| 2 | 0 | uniform | complete | True | 8/8 | 0.222368 m |
| 2 | 0 | adaptive | complete | True | 8/8 | 0.162489 m |
| 2 | 1 | uniform | complete | True | 7/7 | 0.196457 m |
| 2 | 1 | adaptive | complete | True | 7/7 | 0.069461 m |
| 2 | 2 | uniform | complete | True | 7/7 | 0.220692 m |
| 2 | 2 | adaptive | no_result | False | not recorded | 1.185742 m |
| 2 | 3 | uniform | complete | True | 7/7 | 0.078697 m |
| 2 | 3 | adaptive | complete | True | 7/7 | 0.072071 m |
| 2 | 4 | uniform | complete | True | 8/8 | 0.072514 m |
| 2 | 4 | adaptive | complete | True | 8/8 | 0.063311 m |

Observed mapping contact events: 0. Inspection contact events: 0.
Inspections with no physical contact record: 0; unknown is never treated as zero.
Maximum return distance among controller-complete runs: 0.22236817144837936 m.

![All outcomes and physical return errors](outcomes.png)

## Failures and baseline comparison

- Layout 1 seed 3 adaptive: incomplete / dynamic_obstacle_timeout; checks: mission_not_complete, mandatory_points_missing, physical_return_outside_tolerance.
- Layout 2 seed 2 adaptive: no_result / wall_timeout; checks: missing_inspection_result.
Compared with the separate 28/30 baseline: 2 previously failed IDs pass and 2 previously accepted IDs fail.
These are fresh learned-map runs, not identical-map causal comparisons. `baseline-comparison.json` retains every ID; previous failures remain unchanged in the old report.

The final-state diagnostic for layout 1 seed 3 finds two occupied map cells
overlapping the estimated padded body by approximately 6 and 7 mm. At that
recorded state no live circular escape or holding route is available. This
explains the recorded planner refusal, not a demonstrated causal repair.
`layout-1-seed-3-final-state-diagnosis.json` was computed from a marked
metadata/first-pose/final-two-second excerpt; full physical and sensor records
are retained with the failed phase.

Layout 2 seed 2 adaptive did start and run: its final controller sample is at
simulation time 910.368 s, in the returning state. The launcher reached its
1800 s wall timeout, cleaned up its process tree and had no observer result.
This is not classified as a cold-start failure. No completed mission file
exists, so required-point completion is not certified. A separate isolated
retry is needed to distinguish slow execution from continued navigation stall;
it must not replace this failed official outcome.

## Policy measurements and limits

The CSV includes runner-reported recall and localisation estimates; the independent gate audits navigation, contacts and return, not the correctness of those detection scores.
Descriptive policy comparisons use only the 13 pairs where both policies pass; this selection can bias comparisons.
See `summary.json` for paired time/distance summaries. They do not establish a population-level sampling advantage.
Native Mac execution, whole-factory missions, other obstacle behaviours, noise/source-count sweeps and broader recall/efficiency evaluation remain separate work.

## Audit and evidence

```text
python3 scripts/verify_dynamic_study.py --evidence docs/validation/2026-11-26-repaired-five-seed-dynamic --require-pass
```

After later runtime changes, add `--historical` to audit the old records without claiming they validate the new code.
The verifier uses only the Python standard library. Source hashes, exact worlds/configurations, learned maps, full physical truth, projected navigation, launcher results and provenance are retained.
Unsuccessful phases retain complete sensor recordings. Successful phases retain the original local sensor recording path, byte size and digest, together with projected navigation and full physical truth.
A byte index covers all retained files except itself and regenerated `verification.json`; `.gitattributes` protects checkout bytes.
The acceptance-gate record reports the actual `--require-pass` exit status. Failed missions remain failures even if the simulator exits normally.
