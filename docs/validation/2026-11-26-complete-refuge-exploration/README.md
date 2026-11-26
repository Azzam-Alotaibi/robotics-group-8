# Separate physical experiment: complete_refuge

**Not deployed as this variant.** Unselected additional exploration: a stronger complete-route/goal-progress variant passes one seed 3 uniform replay, but has no cross-layout regression campaign. It is not deployed in main.

Accepted 1/1. These outcomes
are not pooled into either the original 30-run study or the selected repair's
12-run validation. Incomplete missions' distances mean final positions, not
successful return errors. Contacts were checked from full observer traces.

| Case | State | Required sampled | Final entrance distance | Physical acceptance |
| --- | --- | --- | ---: | --- |
| layout_0_seed_3 / uniform | complete / None | 8/8 | 0.154591 m | True |

The source differs from pre-fix main `7d0a5b2` only as shown in
`prototype.diff`; source copies and platform-normalised runtime hashes are
retained. Frozen worlds, configuration, noise, field and maps are unchanged.
The selected implementation and its scope are described in the
[recovery report](../2026-11-26-encoder-refuge-recovery/README.md).

Recompute this historical experiment from a repository checkout:

```text
python3 scripts/verify_refuge_recovery.py --evidence docs/validation/2026-11-26-complete-refuge-exploration --historical
```

Adding `--require-pass` deliberately fails if any retained mission failed.
Baseline failures retain full sensor arrays; this experiment's provenance
states which complete controller recordings are included and which remain
local. Complete physical truth and projected navigation are retained.
