"""Odometry-only baseline for the SLAM ablation.

Dead-reckoned wheel odometry from a noisy factory run is compared with the
Webots ground truth up to a given time (the end of mapping, 4999 s in our
runs), the same window the SLAM replays use. Two alignments: first pose (as in the replays) and a best-fit
rigid transform (Umeyama, no scale) as an optimistic bound.

    python tools/odometry_only_error.py ROBOT_DATA_JSONL GROUND_TRUTH_JSONL [UNTIL_S]
"""
import bisect, json, math, sys
import numpy as np

robot_path, truth_path = sys.argv[1], sys.argv[2]
t_end = float(sys.argv[3]) if len(sys.argv) > 3 else 4999.0

odo = []
for line in open(robot_path):
    r = json.loads(line)
    if r.get("type") == "sample" and r["simulation_time_s"] <= t_end:
        o = r["odometry"]
        odo.append((r["simulation_time_s"], o["x_m"], o["y_m"], o["theta_rad"]))

gt_t, gt = [], []
for line in open(truth_path):
    try:
        r = json.loads(line)
    except ValueError:
        continue
    if r.get("type") == "sample":
        p = r["true_pose"]
        gt_t.append(r["simulation_time_s"])
        gt.append((p["x_m"], p["y_m"], p["theta_rad"]))

pairs = []
for t, x, y, th in odo:
    i = min(bisect.bisect_left(gt_t, t), len(gt_t) - 1)
    if abs(gt_t[i] - t) > 0.1:
        continue
    pairs.append(((x, y, th), gt[i]))
O = np.array([[p[0][0], p[0][1]] for p in pairs])
G = np.array([[p[1][0], p[1][1]] for p in pairs])
dth0 = pairs[0][1][2] - pairs[0][0][2]

def stats(name, err):
    print(f"{name}: n={len(err)} median {np.median(err):.2f} m, p95 {np.percentile(err,95):.2f} m, "
          f"max {err.max():.2f} m, RMSE {math.sqrt((err**2).mean()):.2f} m")

# first-pose alignment
c, s = math.cos(dth0), math.sin(dth0)
R = np.array([[c, -s], [s, c]])
A = (O - O[0]) @ R.T + G[0]
stats("first-pose aligned", np.linalg.norm(A - G, axis=1))

# best rigid fit
mo, mg = O.mean(0), G.mean(0)
U, _, Vt = np.linalg.svd((G - mg).T @ (O - mo))
D = np.diag([1, np.sign(np.linalg.det(U @ Vt))])
Rb = U @ D @ Vt
B = (O - mo) @ Rb.T + mg
stats("best rigid fit (Umeyama)", np.linalg.norm(B - G, axis=1))

# heading drift
he = [abs((p[0][2] + dth0 - p[1][2] + math.pi) % (2 * math.pi) - math.pi) for p in pairs]
print(f"heading error (first-pose): median {math.degrees(np.median(he)):.1f} deg, max {math.degrees(max(he)):.1f} deg")
print(f"window 0-{t_end:.0f} s, odometry samples {len(odo)}")
