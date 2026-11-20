# Recovery follow-up

**Later audit:** the aggregate patrol span/distance below does not establish
resumption after yielding. The cart could enter physics sleep after a stop.
The [yielding follow-up](../2026-11-19-yielding/README.md) records that defect,
the corrected experiment fixture, command-versus-displacement checks and
separate central-blockage and passing-lane scenarios. Earlier mission failures
and measured travel remain unchanged.

This follows commit `c12ac51`. The earlier 15-pair experiment is historical
evidence for that version; it has not been repeated in full for this follow-up.
All measurements below use Webots R2025a and the same Python environment.

## Current measured status

| Check | Result |
| --- | --- |
| Component, integration and localisation regressions | 53 passed |
| Original manual factory/device preservation | Passed; 786 collision shapes checked |
| Latest static smoke, layouts 0 and 1, seed 0, two policies | 4/4 complete, independently returned, zero mapping/inspection contacts |
| Latest actual moving-cart missions | Both incomplete with `dynamic_obstacle_timeout`; uniform sampled 3/7 points, adaptive 5/7; zero contacts |
| Actual cart motion | Verified for both policies: approximately 2.01 m patrol span, 8.73 m and 10.72 m travelled |
| Same-record factory replay position RMSE | Baseline 7.076 m; local reanchors alone 5.523 m; reanchors plus conservative corridor observability 2.440 m |
| Fresh factory without perimeter, 1,000 s | Failed site containment; 3.433 m position RMSE, no completed inspection |
| Fresh factory with physical perimeter, 600 s | Approximately 111 m travelled, within the site, zero contacts, 0.432 m mapping position RMSE; mission unfinished at cutoff |

The full factory remains unfinished. The moving-cart mission also remains
unfinished: completing more samples without contact is not a completed task.
The short bounded factory run is not comparable to a full 3,306 s mission and
does not establish long-duration accuracy or successful frozen-map localisation.

## Tracking recovery

The earlier factory recording contained 3,686 keyframes, but the original
tracker accepted only 80. After losing overlap, it kept matching against an old
reference and continued mostly on encoder odometry. Local reanchoring keeps the
same odometry graph and global frame while allowing a new usable scan to serve
as a tracking reference. A rejected reanchor scan itself adds no occupied
endpoints; later successful matches provide new relative constraints.

The factory uses five rejected keyframes before reanchoring and a 0.1 singular
value ratio to avoid treating weak corridor geometry as strong travel evidence.
Standalone defaults remain unchanged. The controlled replay accepted 3,243
keyframes with recovery, against 80 in the baseline. It used the same recorded
scans/encoder data; truth was used only for offline scoring.

The observability threshold was selected after diagnosing this recording.
Replay is diagnostic evidence, not held-out validation or a fresh autonomous
success. Its remaining 2.44 m RMSE is still too large for accepted inspection.
The initial fresh run also escaped the intended site through open exterior
doors onto Webots' infinite collision floor. That failure is retained in
`factory_before_boundary.json`. The separate autonomous world now includes
four visible physical site barriers; navigation receives no site coordinates.

## Dynamic-obstacle recovery and audit

The earlier stable box scarcely moved: its measured span was only 2.4-3.0 cm.
Default box/floor friction cancelled the velocity commands. Those older runs
must be interpreted as inserted stationary-obstacle tests. The earlier tall
box also tipped and did not complete its patrol. See
`legacy_cart_motion_audit.json`; earlier raw outcomes are preserved.

The current 20 kg actor has a low centre of mass and a 0.02 friction contact
approximating rollers. Actual displacement and patrol span are checked, so a
velocity command alone cannot qualify a run as a dynamic test.

Inspection retains every deferred candidate, waits for temporary obstructions,
can approach a live-clear route prefix, and can seek a nearby known-clear
waiting point. A quantised current cell inside a live inflation margin may
exit only along a bounded path that moves away from observed hits and remains
clear on the static map. No occupied/unknown map cell is erased.

For blocked autonomous waits, short reverse pulses require a recently traversed
trail and pass the braking guard each step. They are revoked during manual
stop/sampling or when the trail is unavailable. The latest real runs exercised
this path (16 and 64 logged retreat samples), yet both missions still timed out.
That failure is retained, including all preceding recovery attempts. It is not
reported as successful moving-obstacle avoidance.

## Evidence

`static_latest/` and `dynamic_latest/` contain tables, figures, source manifests
and canonical runtime hashes. `outcomes.json` includes all recovery attempts;
the other scenario directories preserve their individual outcomes. The raw
simulation logs remain in the local validation workspace. The historical
15-pair results are in the sibling `2026-11-19` directory.

The factory replay comparison, its source hashes and trajectory figure are
`factory_replay.json` and `factory_replay.png`. The intermediate reanchor-only
comparison is retained separately. `factory_bounded.json` records the 600 s
cutoff, physical trajectory bounds and unfinished state.

To regenerate the bounded autonomous factory:

```text
python scripts/prepare_autonomous_world.py --site-size 112 56
```

Remaining work includes the persistent yielding/doorway deadlock, independent
full-site mapping and inspection validation, low shelf-board perception below
the lidar plane, and a new full 3-layout x 5-seed suite after recovery stabilises.
