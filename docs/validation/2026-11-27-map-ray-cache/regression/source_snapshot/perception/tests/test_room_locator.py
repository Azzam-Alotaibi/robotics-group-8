"""Checks RoomLocator on hand-made paths past and through the marked doors.

Uses the true marker poses of the Pioneer3dx evaluation world as the marker
map, once exact and once with map errors, and moves the robot in steps the
size of one camera frame.

Run from the repository root:
    python perception/tests/test_room_locator.py
"""
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, REPO)
from perception.aruco_rooms import RoomLocator  # noqa: E402

MARKERS = os.path.join(REPO, "worlds", "aruco_eval_pioneer3dx_markers.json")
STEP = 0.13   # m per frame, Pioneer3dx at 0.7 m/s with a 192 ms camera


def load_map(pos_err=0.0, yaw_err_deg=0.0, seed=0):
    rng = random.Random(seed)
    out = {}
    for m in json.load(open(MARKERS))["markers"]:
        out[m["id"]] = {"room": m["room"],
                        "x": m["x"] + rng.uniform(-pos_err, pos_err),
                        "y": m["y"] + rng.uniform(-pos_err, pos_err),
                        "yaw": math.atan2(m["facing"][1], m["facing"][0])
                        + math.radians(rng.uniform(-yaw_err_deg, yaw_err_deg)),
                        "hits": 5}
    return out


def door(room):
    """Door centre on the marker line and the direction out of the room."""
    ms = [m for m in json.load(open(MARKERS))["markers"] if m["room"] == room]
    return ((ms[0]["x"] + ms[1]["x"]) / 2, (ms[0]["y"] + ms[1]["y"]) / 2), tuple(ms[0]["facing"])


def at(room, out, side=0.0):
    """Point `out` m out of the room along the door normal, `side` m along the wall."""
    (cx, cy), (fx, fy) = door(room)
    return cx + out * fx - side * fy, cy + out * fy + side * fx


def path(*points, step=STEP):
    poses = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / step))
        poses += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, 0.0) for k in range(n)]
    return poses + [(*points[-1], 0.0)]


def run(marker_map, poses, jitter=0.0, seed=1):
    rng = random.Random(seed)
    loc = RoomLocator()
    events = []
    for x, y, th in poses:
        e, l = loc.update(marker_map, (x + rng.gauss(0, jitter), y + rng.gauss(0, jitter), th))
        if e:
            events.append(("in", e))
        if l:
            events.append(("out", l))
    return events, loc.current


def cases():
    # (name, poses, expected events, expected room at the end)
    yield ("into W01 and back out", path(at("W01", 1.5), at("W01", -1.5), at("W01", 1.5)),
           [("in", "W01"), ("out", "W01")], None)
    yield ("into RCV (door faces +x)", path(at("RCV", 1.5), at("RCV", -1.5)), [("in", "RCV")], "RCV")
    yield ("into CTS (door faces -x)", path(at("CTS", 1.5), at("CTS", -1.5)), [("in", "CTS")], "CTS")
    yield ("into SEC (narrower door)", path(at("SEC", 1.5), at("SEC", -1.5)), [("in", "SEC")], "SEC")
    yield ("in at 40 deg, off centre", path(at("W02", 1.5, -1.0), at("W02", 0.0, 0.25), at("W02", -1.2, 1.2)),
           [("in", "W02")], "W02")
    yield ("W01, out, then W02", path(at("W01", 1.5), at("W01", -1.5), at("W01", 1.5),
                                      at("W02", 1.5), at("W02", -1.5)),
           [("in", "W01"), ("out", "W01"), ("in", "W02")], "W02")
    yield ("nose into the door and back", path(at("W03", 1.5), at("W03", -0.2), at("W03", 1.5)), [], None)
    yield ("along the corridor past doors", path(at("W01", 0.6, -3.0), at("W02", 0.6, 3.0)), [], None)
    yield ("through the wall beside the door", path(at("W04", 1.5, 2.0), at("W04", -1.5, 2.0)), [], None)
    yield ("standing in the doorway", path(at("W05", 0.1), at("W05", -0.1), at("W05", 0.1), at("W05", -0.1),
                                           step=0.05), [], None)


def main():
    failures = 0
    # facing errors up to 32 deg showed up in the map at camera noise 0.20 offline
    maps = {"exact map": load_map(),
            "map off by 5 cm, 3 deg": load_map(pos_err=0.05, yaw_err_deg=3.0),
            "map off by 5 cm, 3 deg, pose noise 5 cm": load_map(pos_err=0.05, yaw_err_deg=3.0),
            "map facing off by up to 45 deg": load_map(yaw_err_deg=45.0)}
    for label, marker_map in maps.items():
        jitter = 0.05 if "pose noise" in label else 0.0
        print(label)
        for name, poses, want, want_room in cases():
            for seed in range(1, 21 if jitter else 2):
                events, room = run(marker_map, poses, jitter, seed)
                if events != want or room != want_room:
                    failures += 1
                    print(f"  {name}: got {events}, room {room} (seed {seed})  FAIL")
                    break
            else:
                print(f"  {name}: {want or 'no events'}, room {want_room}  ok")

    # only one marker of the door mapped: no door, no events
    one = {k: v for k, v in load_map().items() if not (v["room"] == "W01" and k % 2)}
    events, room = run(one, path(at("W01", 1.5), at("W01", -1.5)))
    ok = events == [] and room is None
    failures += not ok
    print(f"one W01 marker mapped: {events or 'no events'}  {'ok' if ok else 'FAIL'}")

    # two markers of one room on walls at right angles are not a door
    corner = {0: {"room": "X", "x": 0.0, "y": 0.0, "yaw": 0.0, "hits": 5},
              1: {"room": "X", "x": 1.0, "y": 1.0, "yaw": math.pi / 2, "hits": 5}}
    ok = RoomLocator.doors(corner, 3.0) == []
    failures += not ok
    print(f"markers on walls at right angles: no door  {'ok' if ok else 'FAIL'}")

    # every room's markers pair into exactly one door
    doors = RoomLocator.doors(load_map(), 3.0)
    rooms = sorted(d[1] for d in doors)
    ok = len(rooms) == len(set(rooms)) == len({m["room"] for m in load_map().values()})
    failures += not ok
    print(f"{len(doors)} doors from {len(load_map())} markers, one per room  {'ok' if ok else 'FAIL'}")

    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
