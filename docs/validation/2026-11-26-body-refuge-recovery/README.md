# Separate physical experiment: pose_refuge

**Not deployed as this variant.** Rejected: it repairs seed 3 uniform but loses the guard-only success on seed 1 adaptive, ending at 7/9 points. Early retreat preempted productive motion.

Accepted 1/2. These outcomes
are not pooled into either the original 30-run study or the selected repair's
12-run validation. Incomplete missions' distances mean final positions, not
successful return errors. Contacts were checked from full observer traces.

| Case | State | Required sampled | Final entrance distance | Physical acceptance |
| --- | --- | --- | ---: | --- |
| layout_0_seed_1 / adaptive | incomplete / dynamic_obstacle_timeout | 7/9 | 1.246246 m | False |
| layout_0_seed_3 / uniform | complete / None | 8/8 | 0.023598 m | True |

The source differs from pre-fix main `7d0a5b2` only as shown in
`prototype.diff`; source copies and platform-normalised runtime hashes are
retained. Frozen worlds, configuration, noise, field and maps are unchanged.
The selected implementation and its scope are described in the
[recovery report](../2026-11-26-encoder-refuge-recovery/README.md).

Recompute this historical experiment from a repository checkout:

```text
python3 scripts/verify_refuge_recovery.py --evidence docs/validation/2026-11-26-body-refuge-recovery --historical
```

Adding `--require-pass` deliberately fails if any retained mission failed.
Baseline failures retain full sensor arrays; this experiment's provenance
states which complete controller recordings are included and which remain
local. Complete physical truth and projected navigation are retained.
