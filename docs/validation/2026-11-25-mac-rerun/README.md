# Reported Mac navigation rerun

User-supplied screenshot of Kaiyu Mac rerun report; original Mac raw logs have not been independently read here.

This is external-platform confirmation of `c1f42cc`, not a new independently audited raw-log dataset. Environment reported: macOS 15.7.9 (24G830), Webots R2025a, Python 3.14.6. The local `38e42d1` variant adds `near_small_obstacles()`; that optional-selector change is not merged into main by this report.

All five test scripts reportedly passed on both versions. Both supplied replays had a zero-second idle-veto latch. As expected, the frozen old poses later produced `no_navigation_progress`; physical checkpoint reruns, not replay terminal states, establish completion.

| Version | Case | Stops | Mandatory | Optional abandoned | Contacts | True return error |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| main | `v2_all/layout_0_seed_0/uniform` | 12 | 11/11 | 1 | 0 | 0.065 m |
| main | `v2_all_l0s4/layout_0_seed_4/uniform` | 18 | 9/9 | 2 | 0 | 0.213 m |
| main | `v2_all_l12/layout_2_seed_3/uniform` | 13 | 7/7 | 1 | 0 | 0.070 m |
| main | `v2_grid/layout_1_seed_4/adaptive` | 10 | 10/10 | 0 | 0 | 0.060 m |
| main | `v2_grid/layout_1_seed_4/uniform` | 10 | 10/10 | 0 | 0 | 0.039 m |
| main | `v2_grid/layout_2_seed_3/uniform` | 7 | 7/7 | 0 | 0 | 0.078 m |
| main | `v2_grid/layout_2_seed_4/uniform` | 7 | 7/7 | 0 | 0 | 0.082 m |
| Mac selector | `v2_all/layout_0_seed_0/uniform` | 12 | 11/11 | 0 | 0 | 0.174 m |
| Mac selector | `v2_all_l0s4/layout_0_seed_4/uniform` | 18 | 9/9 | 0 | 0 | 0.112 m |
| Mac selector | `v2_all_l12/layout_2_seed_3/uniform` | 15 | 7/7 | 2 | 0 | 0.026 m |

The ten completed checkpoint cases met the reported acceptance criteria. Maximum reported true return error was 0.213 m, below 0.35 m. The report separately records two macOS cold-start failures before controllers/logging began for main layout 0 seed 0; those infrastructure attempts are retained as failures and are not counted as completed missions. Its successful table row uses the third, normally started attempt.

Original log locations on Kaiyu Mac:

- `~/Documents/checkpoint_main/results.json` (contains an unsuccessful layout 0 seed 0 startup record).
- `~/Documents/checkpoint_main_l0s0b/results.json` (valid layout 0 seed 0 rerun).
- `~/Documents/checkpoint_macsel/results.json`.

The remaining reported issue was that runner timeouts left Webots alive and blocked later runs. See the separate runner-cleanup change and `scripts/test_experiment_launcher.py`. Mac must rerun that new launcher test after updating main; the navigation report predates the cleanup fix.

Source screenshot: [reported-results.png](reported-results.png).
