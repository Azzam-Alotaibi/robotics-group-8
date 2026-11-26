# Recorded-state diagnosis: layout 0, seed 3, uniform

The frozen `a4d6731` baseline ended `incomplete / dynamic_obstacle_timeout`
after 7 of 8 mandatory grid candidates, at 398.368 s of mission time. There
were zero contact events. Its final physical distance from the entrance was
1.381084 m; this is an incomplete mission, not a successful return.

Unlike the layout 0 / seed 1 adaptive failure, the final estimated padded
body is entirely within known-free map cells. Its estimated map pose is
`(0.449507, 1.348468, -1.978533)` and its grid cell is `(15, 44)`.
Reconstructing the final two seconds of primary lidar, sonar and low safety
lidar readings gives nine live hit cells. The current cell lies within the
live obstacle inflation. The frozen circular planner has a ten-cell static
route to the retained target, but neither live circular escape nor holding
search returns a route. Neither rear clearance nor a verified reverse trail
is available in the final record.

The recorded planning rejection is reproducible, but this does not establish
that every physically safe trajectory is impossible. In particular, the
failure must not be described as the same unknown-map overlap found in seed
1. No successful changed physical trajectory is demonstrated here.

The full controller recording is retained as `robot-recording.jsonl.gz`.
With the project dependencies and matching runtime installed, reproduce:

```text
python3 scripts/diagnose_dynamic_study_case.py docs/validation/2026-11-26-five-seed-dynamic layout_0_seed_3 uniform
```

Use `--code` with a matching historical checkout if the runtime has changed.
The tool inspects recorded feasibility; it does not run a physical replay.
