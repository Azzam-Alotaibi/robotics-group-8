# Recorded-state diagnosis: layout 0, seed 1, adaptive

The `a4d6731` baseline ended `incomplete / dynamic_obstacle_timeout` after
8 of 9 ordinary grid candidates. No optional points were involved. There
were zero contact events; the robot stopped 0.980077 m from the entrance.
That is its final distance after an incomplete mission, not a successful return.

At 229.024 s the estimated map pose was approximately
`(-0.548250, 0.915993, -1.458646)`. At 229.536 s it was
`(-0.645156, 0.887395, -1.466414)`. The roughly one-cell outward shift left
the estimated padded body overlapping three cells that are neither known
free nor occupied:

| Map cell | Occupancy probability | Maximum recorded footprint overlap |
| --- | ---: | ---: |
| (4, 40) | 0.450166 | 0.074634 m |
| (4, 41) | 0.622459 | 0.073602 m |
| (4, 42) | 0.622459 | 0.053076 m |

`GridMap` treats probabilities at or below 0.35 as known free and at or above
0.65 as occupied. These three cells are uncertain/unknown. The occupied-margin
escape exception deliberately does not apply to unknown cells.

Reconstructing the last two seconds of primary lidar, sonar and low safety
lidar returns gives 8 live hit cells. The current cell is inside live obstacle
inflation. The frozen static circular planner still has a seven-cell route to
the retained target, but the live circular escape and holding searches return
no route. The final record has neither verified rear-sonar clearance nor a
recent encoder trail authorising reverse motion. The mission remains stopped
until its existing 60 s dynamic waiting deadline expires.

The physical observer also records the cart yielding near the stopped robot.
The recorded state's safety/planning rejection is established; the underlying
reason for the localisation correction and a physically successful recovery
have not been established by this offline diagnosis. The baseline's frozen
map, safety envelopes and sampling requirements were left unchanged.

The complete controller recording, including drive scans, is retained as
`robot-recording.jsonl.gz`; `diagnosis.json` contains the recomputed state.
With project dependencies installed, reproduce the diagnosis using the
recorded runtime:

```text
python3 scripts/diagnose_dynamic_study_case.py docs/validation/2026-11-26-five-seed-dynamic layout_0_seed_1 adaptive
```

If later navigation/localisation code has changed, supply `--code` pointing
to a checkout whose runtime matches this archive. This tool does not simulate
a changed trajectory and cannot demonstrate recovery or mission completion.
