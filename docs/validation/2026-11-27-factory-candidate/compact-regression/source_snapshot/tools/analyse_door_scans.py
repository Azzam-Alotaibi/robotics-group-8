"""Turns aruco_eval logs into numbers per robot, camera noise, scan kind
(turn in place or straight pass) and turn rate or speed.

    python tools/analyse_door_scans.py <logs...> --out results/aruco

Reports room confirmation, detection recall and false positives, marker
position error using the true pose (checked at a few step lags, lag 0 should
be best), map error using odometry, odometry heading error, and the signed
error in the robot frame, which shows a wrong camera mount.
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MAX_INCIDENCE = math.radians(65)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pct(vals, q):
    if not vals:
        return float("nan")
    s = sorted(vals)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


def load_log(path):
    meta, runs = None, {}
    for line in open(path):
        rec = json.loads(line)
        t = rec["type"]
        if t == "meta":
            meta = rec
        elif t == "scan":
            runs[rec["run"]] = {"scan": rec, "steps": {}, "frames": [], "end": None}
        elif t == "step":
            runs[rec["run"]]["steps"][rec["step"]] = rec
        elif t == "frame":
            runs[rec["run"]]["frames"].append(rec)
        elif t == "end":
            runs[rec["run"]]["end"] = rec
    if meta is None:
        sys.exit(f"{path}: no meta record")
    return meta, [r for r in runs.values() if r["end"] is not None]


def load_truth(meta):
    plan = json.load(open(os.path.join(ROOT, meta["plan"])))
    stem = os.path.splitext(os.path.join(ROOT, plan["world"]))[0]
    truth = json.load(open(stem + "_markers.json"))
    return {m["id"]: m for m in truth["markers"]}, truth["marker_size"]


def to_world(pose, ox, oy):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return x + c * ox - s * oy, y + s * ox + c * oy


# the detector misses markers within about 19 px of the image edge
EDGE_MARGIN_PX = 20


def expected_view(meta, size, pose, m):
    """Returns (state, expected size in px) for marker m from this pose.

    detectable: fully in the image with a margin, facing within 65 deg, big
    enough. out: behind, seen from the back or clearly outside. borderline:
    the rest, e.g. cut by the image edge.
    """
    fwd, left, hc = meta["mount"]
    cx, cy = to_world(pose, fwd, left)
    th = pose[2]
    fx = meta["width"] / (2 * math.tan(meta["fov"] / 2))
    fxn, fyn = m["facing"]
    rx, ry = -fyn, fxn   # viewer's right when facing the board
    us, depths = [], []
    for k in (-0.5, 0.5):
        px_, py_ = m["x"] + k * size * rx - cx, m["y"] + k * size * ry - cy
        depth = math.cos(th) * px_ + math.sin(th) * py_
        lat = -math.sin(th) * px_ + math.cos(th) * py_
        depths.append(depth)
        if depth > 0.05:
            us.append(meta["width"] / 2 - fx * lat / depth)
    vx, vy = m["x"] - cx, m["y"] - cy
    dist = math.hypot(vx, vy)
    incidence = math.acos(max(-1.0, min(1.0, -(fxn * vx + fyn * vy) / dist)))
    if len(us) < 2 or incidence >= math.pi / 2:
        return "out", 0.0
    depth = sum(depths) / 2
    px = fx * size / depth   # edge height in the image, not shortened by the turn
    lo, hi = min(us), max(us)
    if hi < -EDGE_MARGIN_PX or lo > meta["width"] + EDGE_MARGIN_PX:
        return "out", px
    inside = lo >= EDGE_MARGIN_PX and hi <= meta["width"] - EDGE_MARGIN_PX
    if inside and incidence < MAX_INCIDENCE and px >= meta["min_side_px"] + 2:
        return "detectable", px
    return "borderline", px


def analyse(path):
    meta, runs = load_log(path)
    truth, size = load_truth(meta)
    every = meta["every"]
    out = []
    lag_err = {lag: [] for lag in range(every)}
    bias_fwd, bias_range, pitches = [], [], []

    for run in runs:
        scan, steps, frames = run["scan"], run["steps"], run["frames"]
        pitches += [math.degrees(st["pitch"]) for st in steps.values() if "pitch" in st]
        room = scan["room"]
        door_ids = [i for i, m in truth.items() if m["door"] == scan["door"]]
        confirmed = [f["new_door_room"] for f in frames if f["new_door_room"]]
        conf_heading = None
        for f in frames:
            if f["new_door_room"]:
                conf_heading = math.degrees(steps[f["step"]]["true"][2])
                break

        detectable = detected = extra = false_pos = 0
        pos_err, yaw_err = [], []
        in_view = set()   # rooms whose markers were in the picture at some point
        for f in frames:
            pose = steps[f["step"]]["true"]
            seen = {o["id"]: o for o in f["observations"]}
            for i, m in truth.items():
                state, _ = expected_view(meta, size, pose, m)
                if state != "out":
                    in_view.add(m["room"])
                if state == "detectable":
                    detectable += 1
                    detected += i in seen
                elif i in seen:
                    if state == "borderline":
                        extra += 1        # image edge, steep angle or near the size limit
                    else:
                        false_pos += 1
            for i, o in seen.items():
                m = truth.get(i)
                if m is None:
                    false_pos += 1
                    continue
                # timing check on turns only: when driving straight the detector's
                # small range bias points partly along the motion, and an earlier
                # pose cancels some of it (tested on the stand-in, where lag 0 is
                # true by construction: best lag went 0, 1, 2 as the bias grew)
                for lag in range(every if scan.get("kind", "turn") == "turn" else 0):
                    p = steps.get(f["step"] - lag)
                    if p is not None:
                        wx, wy = to_world(p["true"], o["x"], o["y"])
                        lag_err[lag].append(math.hypot(wx - m["x"], wy - m["y"]))
                wx, wy = to_world(pose, o["x"], o["y"])
                pos_err.append(math.hypot(wx - m["x"], wy - m["y"]))
                # signed error in the robot frame shows a wrong camera mount
                c, s_ = math.cos(pose[2]), math.sin(pose[2])
                dx, dy = m["x"] - pose[0], m["y"] - pose[1]
                tx, ty = c * dx + s_ * dy, -s_ * dx + c * dy
                bias_fwd.append(o["x"] - tx)
                bias_range.append(o["dist"] - math.hypot(tx - meta["mount"][0], ty - meta["mount"][1]))
                true_yaw = math.atan2(m["facing"][1], m["facing"][0])
                yaw_err.append(abs(math.degrees(wrap(pose[2] + o["yaw"] - true_yaw))))

        map_err, map_yaw_err = [], []
        for i in door_ids:
            got = run["end"]["map"].get(str(i))
            if got is not None:
                m = truth[i]
                map_err.append(math.hypot(got["x"] - m["x"], got["y"] - m["y"]))
                true_yaw = math.atan2(m["facing"][1], m["facing"][0])
                map_yaw_err.append(abs(math.degrees(wrap(got["yaw"] - true_yaw))))

        start, end = scan["start_true"], run["end"]["end_true"]
        kind = scan.get("kind", "turn")
        if kind == "pass":
            # how far the robot strayed from the planned straight line
            p = scan["plan"]
            c, s_ = math.cos(p["start_yaw"]), math.sin(p["start_yaw"])
            drift = max(abs(-s_ * (st["true"][0] - p["x"]) + c * (st["true"][1] - p["y"]))
                        for st in steps.values())
        else:
            drift = math.hypot(end[0] - start[0], end[1] - start[1])
        out.append({
            "robot": meta["robot"], "kind": kind, "rate": scan["rate"],
            "unit": scan.get("unit", "rad/s"), "standoff": scan["plan"]["standoff"],
            "door": scan["door"], "room": room,
            # driving along a corridor can also pass the next door, which is fine
            # as long as that door was really in view
            "confirmed": room in confirmed,
            "other_doors": sum(1 for c in confirmed if c != room and c in in_view),
            "wrong_rooms": sum(1 for c in confirmed if c != room and c not in in_view),
            "confirm_heading_deg": conf_heading,
            "detectable": detectable, "detected": detected, "extra": extra, "false_pos": false_pos,
            "pos_err": pos_err, "yaw_err": yaw_err,
            "map_markers": len(map_err), "door_markers": len(door_ids), "map_err": map_err,
            "map_yaw_err": map_yaw_err,
            "odom_heading_err_deg": abs(math.degrees(wrap(run["end"]["end_odom"][2] - end[2]))),
            "odom_pos_err_m": math.hypot(run["end"]["end_odom"][0] - end[0], run["end"]["end_odom"][1] - end[1]),
            "travelled_m": math.hypot(end[0] - start[0], end[1] - start[1]),
            "turned_deg": abs(math.degrees(sum(
                wrap(steps[k]["true"][2] - steps[k - 1]["true"][2])
                for k in sorted(steps) if k - 1 in steps))),
            "drift_m": drift,
        })
    lag_med = {lag: statistics.median(v) for lag, v in lag_err.items() if v}
    meta["bias"] = {
        "forward_cm": statistics.mean(bias_fwd) * 100 if bias_fwd else float("nan"),
        "range_cm": statistics.mean(bias_range) * 100 if bias_range else float("nan"),
        "range_sd_cm": statistics.stdev(bias_range) * 100 if len(bias_range) > 1 else float("nan"),
        "pitch_med_deg": statistics.median(pitches) if pitches else float("nan"),
    }
    return meta, out, lag_med


def summarise(rows):
    det = sum(r["detectable"] for r in rows)
    pe = [e for r in rows for e in r["pos_err"]]
    ye = [e for r in rows for e in r["yaw_err"]]
    me = [e for r in rows for e in r["map_err"]]
    mye = [e for r in rows for e in r["map_yaw_err"]]
    return {
        "doors": len(rows),
        "confirmed": sum(r["confirmed"] for r in rows),
        "wrong_rooms": sum(r["wrong_rooms"] for r in rows),
        "other_doors": sum(r["other_doors"] for r in rows),
        "recall": sum(r["detected"] for r in rows) / det if det else float("nan"),
        "detectable_frames": det,
        "false_pos": sum(r["false_pos"] for r in rows),
        "pos_err_med_cm": pct(pe, 0.5) * 100, "pos_err_p95_cm": pct(pe, 0.95) * 100,
        "pos_err_max_cm": max(pe) * 100 if pe else float("nan"),
        "yaw_err_med_deg": pct(ye, 0.5), "yaw_err_max_deg": max(ye) if ye else float("nan"),
        "mapped": f"{sum(r['map_markers'] for r in rows)}/{sum(r['door_markers'] for r in rows)}",
        "map_err_med_cm": pct(me, 0.5) * 100, "map_err_max_cm": max(me) * 100 if me else float("nan"),
        "map_yaw_err_max_deg": max(mye) if mye else float("nan"),
        "odom_heading_err_med_deg": pct([r["odom_heading_err_deg"] for r in rows], 0.5),
        "odom_pos_err_med_cm": pct([r["odom_pos_err_m"] for r in rows], 0.5) * 100,
        "max_drift_cm": max(r["drift_m"] for r in rows) * 100,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--out", help="folder for summary.csv and runs.csv")
    args = ap.parse_args()

    all_rows, summary = [], []
    for path in args.logs:
        meta, rows, lag_med = analyse(path)
        all_rows += rows
        best = min(lag_med, key=lag_med.get) if lag_med else None
        noise = meta.get("camera_noise", 0.0)
        for r in rows:
            r["noise"] = noise
        print(f"{os.path.basename(path)}: {meta['robot']}, camera noise {noise}, {len(rows)} runs, "
              f"perception error by step lag (median cm): "
              + (", ".join(f"{k}: {v * 100:.1f}" for k, v in sorted(lag_med.items()))
                 + f"  -> best lag {best}" if lag_med else "only checked on turn runs"))
        if best not in (0, None):
            print(f"  WARNING: images match the pose {best} steps earlier; frame timing is off")
        b = meta["bias"]
        print(f"  mean signed error: forward {b['forward_cm']:+.2f} cm, range {b['range_cm']:+.2f} cm "
              f"(sd {b['range_sd_cm']:.2f}); body pitch median {b['pitch_med_deg']:+.2f} deg (nose up +), "
              f"camera mount used {tuple(round(v, 4) for v in meta['mount'])}")
        for kind, rate in sorted({(r["kind"], r["rate"]) for r in rows}):
            sel = [r for r in rows if r["kind"] == kind and r["rate"] == rate]
            summary.append({"robot": meta["robot"], "noise": noise, "kind": kind, "rate": rate,
                            "unit": sel[0]["unit"],
                            "standoff_m": statistics.median(r["standoff"] for r in sel),
                            **summarise(sel)})

    cols = ["robot", "noise", "kind", "rate", "unit", "standoff_m", "doors", "confirmed", "wrong_rooms", "other_doors",
            "detectable_frames", "recall", "false_pos",
            "pos_err_med_cm", "pos_err_p95_cm", "yaw_err_med_deg", "yaw_err_max_deg",
            "mapped", "map_err_med_cm", "map_err_max_cm", "map_yaw_err_max_deg",
            "odom_heading_err_med_deg", "odom_pos_err_med_cm", "max_drift_cm"]
    print()
    print(" | ".join(cols))
    for s in summary:
        print(" | ".join(f"{s[c]:.3g}" if isinstance(s[c], float) else str(s[c]) for c in cols))

    flagged = [r for r in all_rows if r["drift_m"] > 0.05]
    for r in flagged:
        what = "off its line" if r["kind"] == "pass" else "while turning"
        print(f"WARNING: {r['robot']} {r['door']} @ {r['rate']} {r['unit']}: robot moved {r['drift_m']:.2f} m "
              f"{what} (collision?), check this run")
    missed = [r for r in all_rows if not r["confirmed"]]
    for r in missed:
        moved = (f"drove {r['travelled_m']:.1f} m" if r["kind"] == "pass"
                 else f"turned {r['turned_deg']:.0f} deg")
        print(f"not confirmed: {r['robot']} {r['kind']} {r['door']} @ {r['rate']} {r['unit']} "
              f"({r['detected']}/{r['detectable']} detectable frames detected, {moved})")

    if args.out:
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, "summary.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
            w.writeheader()
            w.writerows(summary)
        keys = [k for k in all_rows[0] if not isinstance(all_rows[0][k], list)]
        with open(os.path.join(args.out, "runs.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys + ["pos_err_med_cm", "map_err_max_cm"])
            w.writeheader()
            for r in all_rows:
                row = {k: r[k] for k in keys}
                row["pos_err_med_cm"] = pct(r["pos_err"], 0.5) * 100
                row["map_err_max_cm"] = max(r["map_err"]) * 100 if r["map_err"] else ""
                w.writerow(row)
        print(f"\nwrote {args.out}/summary.csv and runs.csv")


if __name__ == "__main__":
    main()
