# Handoff: autonomous temperature-hotspot inspection robot

Status as of 5 December 2026. Read this first, then `submission_demo/README.md`
(full results with evidence paths) and `report/report.pdf`.

## 1. What the system does

A differential-drive robot in Webots R2025a, with all core algorithms written by
the team (no ROS, no external SLAM library):

1. **SLAM** while exploring an unknown building: point-to-line ICP scan matching,
   Huber-robust pose graph, Manhattan-wall prior, frontier exploration.
2. **Map freeze and handoff** to **Grid Markov localisation** (24 LiDAR beams,
   sigma = 0.2 m) on the learned map.
3. **ArUco room identification**: door signs are confirmed by two agreeing
   sightings; a late confirmation replays the stored pose trail.
4. **Navigation with obstacle avoidance**: A* on the inflated map, a safety-scan
   motion guard, and escape/recovery behaviours.
5. **Temperature sampling**: a lattice of mandatory points with 3 readings each.
   `adaptive` adds refinement points where a Gaussian-process heat map gives
   mu + 2 sigma >= 25 C. `route` and `uniform` take no extra points.
6. **Return** to the entrance.

Ground truth goes only to the environment supervisor and the offline audit. The
controller never receives it.

## 2. Results (all final code, "low" sensor noise)

| Scene | Runs | Passed all 15 gates | Contacts | Notes |
|---|---|---|---|---|
| Three rooms (5 seeds x uniform/adaptive) | 10 | 10 | 0 | hotspot recall: uniform 0.80, adaptive 1.00 |
| Three rooms + unmapped moving cart (5 x 2) | 10 | 10 | 0 | closest cart approach 0.50 m |
| Pharmaceutical plant, 17 regions (3 seeds x route/adaptive) | 6 | **5** | 0 | hotspots: adaptive 6/6, route 5/6 |

**The one failure:** route seed 1 in the plant failed
`all_marked_interiors_correctly_labelled`. The robot relabelled room W03
0.26 s after leaving the doorway band, and the audit's 1 s grace window did not
restart. No label was wrong. We **did not** change the audit; the failure is
reported as it is. See `submission_demo/evidence/final_code/plant/factory_route_seed1_windows/NOTE.txt`.

**Claims we must NOT make:**

- We have no statistical comparison: there are only 5 or 3 seeds per condition.
- We cannot say adaptive is generally better than uniform or route.
- We have not tested other noise levels; every run used the "low" setting.
- We have not run on macOS.

Noise settings: odometry sigma = 0.01*sqrt(|ds|) per wheel, LiDAR sigma = 0.005*r,
temperature sigma = 0.1 C. The seed selects the random streams.

**Code-version caveat:** in the plant, adaptive seed 2 and both seed-3 runs used
the code from just before the wall-reverse fix (exploration hash `6fcd92c8`).
All other runs used the final code (`d5d885f5`). This is disclosed in the README
and the report.

## 3. Repository map

| Path | Contents |
|---|---|
| `slam/`, `localisation/`, `perception/`, `integration/`, `temperature_mapping/`, `simulated_sensors/` | Development source. The runtime logic is in `integration/` (`exploration.py`, `inspection.py`, ...) |
| `controllers/`, `worlds/`, `config/`, `maps/` | Webots controllers, worlds and configuration |
| `scripts/` | 570 unit/regression tests (`test_*.py`), audit and replay tools, test fixtures |
| `tools/` | Offline scoring and analysis (`score_factory_hotspots.py`, `check_cart_run.py`, `aggregate_cart_seeds.py`, `replay_video.py`, ...) |
| `submission_demo/` | **The deliverable.** `run_demo.py` launcher, hash-pinned templates, evidence, README |
| `submission_demo/template/` | Pinned three-room runtime (a copy of the source plus scene) |
| `submission_demo/factory_template/` | Pinned plant runtime |
| `submission_demo/scripts/audit_factory_run.py` | Independent 15-gate audit, run automatically after every mission |
| `submission_demo/evidence/final_code/` | `three_rooms/`, `moving_cart/`, `plant/`: one folder per run, plus failure folders, each with `NOTE.txt` |
| `report/` | IEEE report (`report.tex` + `results.tex`, figures, compiled PDF) |
| `video/` | Two replay videos rendered from logs. They are not Webots screen recordings. |
| `docs/`, `results/`, `data/` | Older design notes, validation history and sample logs. Not current claims. |

**The pinned templates are copies.** If you change code in `integration/` etc., the
demo does not change until the template is updated and re-pinned. Templates are
pinned with `tools/pin_factory_template.py`, and `submission_demo/test_delivery.py`
checks the pins. Do not edit files inside `submission_demo/template/` or
`factory_template/` by hand. If you do, the launcher refuses to start
("Pinned template was modified").

## 4. Setup and running

Requirements: Webots R2025a, Python 3.13 (the version all evidence used), and:

```bash
pip install -r requirements.txt     # numpy, scipy, matplotlib, opencv-python
```

From `submission_demo/`:

```bash
python run_demo.py                                    # three rooms, uniform, ~650 s simulated
python run_demo.py --strategy adaptive --seed 3
python run_demo.py --dynamic-cart --strategy adaptive # moving cart
python run_demo.py --scene factory --strategy route   # plant, 2-4.5 h wall time
python run_demo.py --scene factory --strategy adaptive --seed 2
python run_demo.py --show                             # same mission with 3D view (for the live demo)
```

Other options:

- `--output DIR`: the folder must not exist yet.
- `--webots PATH`: needed if Webots is not on PATH. Windows example:
  `D:\Webots\msys64\mingw64\bin\webots.exe`.
- `--port`: use a different port for each mission when running several in
  parallel.

Each run writes `RESULT.txt`, `acceptance.json` (the 15 gates) and
`run-report.json` into its output folder.

Several plant runs can go in parallel on one PC. 16 threads handled 6 at once.
Plant output folders can exceed 1 GB, because of `robot_data*.jsonl`.
`submission_demo/compact_robot_log.py` shrinks them for transfer. **Never commit
run output folders.**

## 5. Verification

```bash
python -m unittest discover -s scripts -p "test_*.py"     # repo root: 570 tests, ~1 min
cd submission_demo && python -m unittest test_delivery    # 9 tests: pins, launcher, cart option
python ../tools/score_factory_hotspots.py <run-folder>    # offline hotspot scoring (uses truth)
```

All 570 + 9 tests passed on 5 December 2026 on Linux (Python 3.13).

## 6. Changes since base commit `fab0093` (branch `fix/factory-runtime-validation-dec02`)

Every fix comes from a real failed mission. Each one has a regression test built
from the failing data and was followed by fresh runs. The failure folders under
`evidence/` keep the original runs.

| Area | Change | Test |
|---|---|---|
| Perception | Two agreeing sightings confirm a sign; a late confirmation replays the pose trail | `test_marker_late_confirmation.py` |
| Inspection | Refinement allowance is 90 s + 2 x route drive time; abandoned cells are not proposed again | `test_extra_point_allowance.py` |
| Inspection | Escape search falls back to "never tighter than the start" when strict search finds no exit | `test_escape_band.py` |
| Inspection | Route-aware adaptive ordering, at most 2 refinement rounds | `test_route_aware_adaptive.py` |
| Exploration | A rejected map refresh keeps the last navigator and retries for 20 s | `test_refresh_grace.py` |
| Exploration | Margin mode: staging to open space still runs when the only unfinished goals are reported cut-off views | `test_margin_limited_exploration.py` |
| Exploration | Wall pocket: reverse at 0.06 m/s when both turns are blocked and the rear is clear | `test_wall_pocket_reverse.py` |
| Navigation | Gap turns keep their direction (no oscillation) | `footprint_search.py` |
| Supervisor | `--dynamic-start`, `--lane` options for the moving cart | `test_delivery.py` |
| Launcher | `--scene factory`, `--strategy`, `--seed`, `--dynamic-cart` | `test_delivery.py` |

Scene changes in the plant: doors widened from 0.75 m to 1.2 m, dead-end
closets removed, plinths raised to 0.36 m. These are **disclosed as
limitations**, not algorithm results. See `factory_template/scene-change.json`.

## 7. Known limitations and open issues

- The audit was written by the same team. It skips samples within 0.35 m of walls,
  and that rule caused the 0.26 s relabelling failure above.
- No loop closure was triggered in the three-room scene. The Manhattan prior
  assumes orthogonal walls.
- Refinement points are best-effort. A marginal hotspot can depend on the sensor
  heading at a single stop: route seed 1 missed hotspot B at 0.51 m from its
  centre (hot radius 0.48 m).
- Runs are not bit-identical across platforms (numpy 2.5.3/2.5.5, OpenCV 5.0/5.1).
- Future work: higher noise levels, more layouts, loop closure robust to
  repeated racks, active re-viewing of signs.

## 8. Still to do (team)

- [ ] Author names in `report/report.tex` and on the team slide
- [ ] Individual contribution statements
- [ ] AI-use declaration, as the module requires
- [ ] Rehearse `python run_demo.py --show` on the presentation machine
      (time a three-room run there first; the plant takes hours, so show
      the video and the evidence instead)
- [ ] Check the page limit in the brief: the report body is 4 pages and the
      references are on page 5

## 9. Rules for further changes

- Do not change the acceptance gates after seeing a failure. Report the failure.
- Do not feed simulator truth into SLAM, localisation or navigation.
- Do not clear unknown map cells to make a run pass.
- After changing runtime code: run the tests, re-pin the template, re-run at
  least one full mission, and update README, `verification.json` and the report
  with real numbers only.
- Code and comments in English.
