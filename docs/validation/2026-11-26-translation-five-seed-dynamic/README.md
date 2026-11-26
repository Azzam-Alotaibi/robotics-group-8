# Fresh five-seed campaign on the productive-translation refuge candidate

**30/30 independently accepted; 30/30 controller-complete.**

## Protocol and source

Frozen candidate based on main `4ce0b71be1e5f6bf4a273fa335f520c064c6a69d`, adding a two-second encoder translation-stagnation requirement to the logical nonprogress retreat. It passed 142 component checks and both physical pilots before collection. No runtime edits occurred during collection. Selection for main requires review of every outcome.
Windows Webots R2025a, Python 3.13.9, three independent layout runners. Seeds 0–4; uniform and adaptive policies share each newly learned map, field, noise seed, physical checkpoint and candidate list.
There are 15 fresh mapping runs without the actor, followed by 30 planned inspection outcomes with a central moving cart. Checkpoint restoration restores a pose, not all ODE dynamic state.
Unchanged protocol: low odometry/LiDAR noise, 0.1 m map cells, 0.32 m navigation radius, 0.25 m/s, 1.2 m sampling spacing, three readings, safety LiDAR required; no snapping, refinement or en-route sampling.
Two randomized Gaussian heat sources per seed; overlapping sources may form one accessible hotspot region. Cart route y = −1.5 m, 0.15 m/s with reciprocal yielding.
Mission timeout 1790 s, observer simulation limit 1800 s and wall limit 1800 s per phase. The runner uses --limit 1800. The controller return tolerance remains 0.08 m.
Acceptance requires every mandatory sample, valid repeated readings, zero physical contacts, verified cart movement/encounters and true return strictly below 0.35 m. Missing contact observations are unknown, never zero.
Every planned failure remains in the denominator. Earlier 28/30 campaigns and successful selected checkpoint replays remain separate; no failed result is replaced by a retry.

## Every planned outcome

| Layout | Seed | Strategy | Accepted | State / reason | Mandatory sampled | Physical return |
| --- | --- | --- | --- | --- | ---: | ---: |
| 0 | 0 | uniform | True | complete / None | 8/8 | 0.145888 m |
| 0 | 0 | adaptive | True | complete / None | 8/8 | 0.052534 m |
| 0 | 1 | uniform | True | complete / None | 9/9 | 0.028949 m |
| 0 | 1 | adaptive | True | complete / None | 9/9 | 0.036154 m |
| 0 | 2 | uniform | True | complete / None | 9/9 | 0.077298 m |
| 0 | 2 | adaptive | True | complete / None | 9/9 | 0.088904 m |
| 0 | 3 | uniform | True | complete / None | 8/8 | 0.021323 m |
| 0 | 3 | adaptive | True | complete / None | 8/8 | 0.073590 m |
| 0 | 4 | uniform | True | complete / None | 8/8 | 0.168314 m |
| 0 | 4 | adaptive | True | complete / None | 8/8 | 0.186787 m |
| 1 | 0 | uniform | True | complete / None | 11/11 | 0.131976 m |
| 1 | 0 | adaptive | True | complete / None | 11/11 | 0.072102 m |
| 1 | 1 | uniform | True | complete / None | 10/10 | 0.194878 m |
| 1 | 1 | adaptive | True | complete / None | 10/10 | 0.196301 m |
| 1 | 2 | uniform | True | complete / None | 9/9 | 0.053046 m |
| 1 | 2 | adaptive | True | complete / None | 9/9 | 0.204808 m |
| 1 | 3 | uniform | True | complete / None | 8/8 | 0.221237 m |
| 1 | 3 | adaptive | True | complete / None | 8/8 | 0.055068 m |
| 1 | 4 | uniform | True | complete / None | 9/9 | 0.195095 m |
| 1 | 4 | adaptive | True | complete / None | 9/9 | 0.087801 m |
| 2 | 0 | uniform | True | complete / None | 8/8 | 0.110574 m |
| 2 | 0 | adaptive | True | complete / None | 8/8 | 0.125502 m |
| 2 | 1 | uniform | True | complete / None | 7/7 | 0.196457 m |
| 2 | 1 | adaptive | True | complete / None | 7/7 | 0.060981 m |
| 2 | 2 | uniform | True | complete / None | 7/7 | 0.302118 m |
| 2 | 2 | adaptive | True | complete / None | 7/7 | 0.244929 m |
| 2 | 3 | uniform | True | complete / None | 7/7 | 0.078697 m |
| 2 | 3 | adaptive | True | complete / None | 7/7 | 0.004640 m |
| 2 | 4 | uniform | True | complete / None | 8/8 | 0.072514 m |
| 2 | 4 | adaptive | True | complete / None | 8/8 | 0.041208 m |

Inspection outcomes without physical contact observations: 0.
Maximum physical return error among controller-complete outcomes: 0.30211848244426576 m.

![All planned outcomes](outcomes.png)

## Evidence and limits

```text
python3 scripts/verify_dynamic_study.py --evidence docs/validation/2026-11-26-translation-five-seed-dynamic --require-pass
```

Add --historical after subsequent runtime edits. The independent verifier uses retained physical traces, maps, worlds, configurations and source hashes; normal launcher exit alone cannot pass a mission.
Failed phases retain full sensor recordings. All phases retain full physical truth and projected navigation; per-phase provenance records original sensor recording path, bytes and SHA-256. Successful full sensor recordings remain local.
CSV recall and localisation scores are runner-reported, not independently certified by the navigation gate. Paired time/distance statistics include only pairs where both policies passed; this selection is explicit.
This compact-layout stress study does not establish native Mac, whole-factory, broader obstacle behaviours, noise/source-count sweeps or a general sampling advantage. Ground truth is used for simulation/evaluation only.
