"""Puts ArUco markers beside storage-room doors and writes a new world.

Rooms and doors come from plant_layout.json, walls from the base world.
Two markers per door, one each side at camera height, with different ids for
the same room. The robot only gets marker_ids.json. Markers already in the
base world are taken out first, so running it again replaces them.
--eval also sets up the aruco_eval controller and writes a scan plan: turns
in place in front of each door, or with --pass, straight drives past them.

    python tools/place_markers.py --robot pioneer3dx --base <world> --out worlds/<name>.wbt [--eval]
"""
import argparse
import json
import math
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_markers import BORDER, PX, SIZE, marker_node, write_textures  # noqa: E402
from perception.room_perception import CAMERA_MOUNTS  # noqa: E402

BOARD = SIZE * (PX + 2 * BORDER) / PX   # full board width including the white margin
BOARD_THICK = 0.002
WALL_GAP = 0.002                        # keep the board just off the wall surface
EPS = 1e-6

# node type in the world file, and a footprint radius for the clearance check
ROBOTS = {
    "turtlebot3": {"node": "TurtleBot3Burger", "radius": 0.12},
    "pioneer3dx": {"node": "Pioneer3dx", "radius": 0.33},
}

WALL_RE = re.compile(
    r'SolidBox \{\s*translation (\S+) (\S+) (\S+)\s*name "(wall_[^"]*)"\s*size (\S+) (\S+) (\S+)')
ROBOT_RE = re.compile(r'DEF INSPECTION_ROBOT (\S+) \{')


def load_walls(world_text):
    walls = []
    for m in WALL_RE.finditer(world_text):
        x, y, _, name, sx, sy, _ = m.groups()
        x, y, sx, sy = float(x), float(y), float(sx), float(sy)
        walls.append((name, x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return walls


def doors_of(room, doors):
    """Doors on the room boundary, with the outward normal of that wall."""
    x0, x1, y0, y1 = room["bounds"]
    found = []
    for d in doors:
        c, lo, hi = d["coord"], d["lo"], d["hi"]
        if d["orientation"] == "h" and lo >= x0 - EPS and hi <= x1 + EPS:
            if abs(c - y0) < EPS:
                found.append((d, (0.0, -1.0)))
            elif abs(c - y1) < EPS:
                found.append((d, (0.0, 1.0)))
        elif d["orientation"] == "v" and lo >= y0 - EPS and hi <= y1 + EPS:
            if abs(c - x0) < EPS:
                found.append((d, (-1.0, 0.0)))
            elif abs(c - x1) < EPS:
                found.append((d, (1.0, 0.0)))
    return found


def wall_under(walls, door, along_lo, along_hi):
    """The wall box that fully covers [along_lo, along_hi] on the door's wall line."""
    c = door["coord"]
    for name, xa, xb, ya, yb in walls:
        if door["orientation"] == "h":
            if ya - EPS <= c <= yb + EPS and xa - EPS <= along_lo and along_hi <= xb + EPS:
                return name, yb - ya
        else:
            if xa - EPS <= c <= xb + EPS and ya - EPS <= along_lo and along_hi <= yb + EPS:
                return name, xb - xa
    return None, None


def door_centre(door):
    mid = (door["lo"] + door["hi"]) / 2
    return (mid, door["coord"]) if door["orientation"] == "h" else (door["coord"], mid)


def point_box_dist(px, py, box):
    _, xa, xb, ya, yb = box
    dx = max(xa - px, 0.0, px - xb)
    dy = max(ya - py, 0.0, py - yb)
    return math.hypot(dx, dy)


def ray_to_wall(walls, ox, oy, dx, dy):
    """Distance along (dx, dy) from (ox, oy) to the first wall box hit."""
    best = math.inf
    for _, xa, xb, ya, yb in walls:
        tmin, tmax = -math.inf, math.inf
        for o, d, lo, hi in ((ox, dx, xa, xb), (oy, dy, ya, yb)):
            if abs(d) < EPS:
                if not lo <= o <= hi:
                    break
            else:
                t1, t2 = (lo - o) / d, (hi - o) / d
                tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
        else:
            if tmax >= max(tmin, 0.0) and tmin > EPS:
                best = min(best, tmin)
    return best


def scan_start(walls, door, normal, standoff, radius, wall_thick):
    """Start pose in front of a door, or None and the reason.

    Stands `standoff` m out from the wall (mid-way if the space is narrower),
    facing along the wall 30 deg past it, then turns clockwise through the
    door direction.
    """
    nx, ny = normal
    cx, cy = door_centre(door)
    face = wall_thick / 2
    free = ray_to_wall(walls, cx + nx * (face + 0.01), cy + ny * (face + 0.01), nx, ny) + 0.01
    dist = min(standoff, face + free / 2)
    x, y = cx + nx * dist, cy + ny * dist
    clear = min(point_box_dist(x, y, w) for w in walls)
    if clear < radius + 0.05:
        return None, f"only {clear:.2f} m from the nearest wall at {dist:.2f} m out"
    tx, ty = ny, -nx   # turning clockwise 90 deg from this faces the door
    start_yaw = math.atan2(ty, tx) + math.radians(30)
    return {"x": round(x, 4), "y": round(y, 4),
            "start_yaw": round(math.atan2(math.sin(start_yaw), math.cos(start_yaw)), 6),
            "sweep": round(math.radians(240), 6), "standoff": round(dist, 3),
            "wall_clearance": round(clear, 3)}, None


def pass_start(walls, door, normal, dist, length, radius):
    """Straight drive past a door, parallel to the wall, or None and the reason.

    The line is `dist` m out from the wall centre line and runs `length` m
    either side of the door centre, in the same direction as the turn scans
    start facing. Every point on it has to clear the walls.
    """
    nx, ny = normal
    cx, cy = door_centre(door)
    tx, ty = ny, -nx
    x0, y0 = cx + nx * dist - tx * length, cy + ny * dist - ty * length
    n = int(round(2 * length / 0.05))
    clear = min(min(point_box_dist(x0 + tx * 0.05 * k, y0 + ty * 0.05 * k, w) for w in walls)
                for k in range(n + 1))
    if clear < radius + 0.05:
        return None, f"path {dist:.2f} m out comes {clear:.2f} m from a wall"
    return {"kind": "pass", "x": round(x0, 4), "y": round(y0, 4),
            "start_yaw": round(math.atan2(ty, tx), 6), "length": round(2 * length, 3),
            "standoff": round(dist, 3), "wall_clearance": round(clear, 3)}, None


def robot_block(world_text, robot):
    m = ROBOT_RE.search(world_text)
    if not m:
        sys.exit("no DEF INSPECTION_ROBOT node in the base world")
    if m.group(1) != ROBOTS[robot]["node"]:
        sys.exit(f"base world robot is {m.group(1)}, not {ROBOTS[robot]['node']} "
                 f"(--robot {robot}); use the matching base world")
    end = world_text.index("extensionSlot [", m.start())
    return m.start(), end


def edit_robot_header(world_text, robot, pose=None, controller=None, supervisor=False,
                      controller_args=None):
    """Change the robot's pose, controller and supervisor fields; z is kept."""
    a, b = robot_block(world_text, robot)
    head = world_text[a:b]
    if pose is not None:
        z = float(re.search(r'translation \S+ \S+ (\S+)', head).group(1))
        head = re.sub(r'translation [^\n]*', f'translation {pose[0]} {pose[1]} {z}', head, count=1)
        head = re.sub(r'rotation [^\n]*', f'rotation 0 0 1 {pose[2]}', head, count=1)
    if controller is not None:
        head = re.sub(r'controller "[^"]*"', f'controller "{controller}"', head, count=1)
    if controller_args is not None:
        head = re.sub(r'\n\s*controllerArgs \[[^\]]*\]', '', head)
        quoted = " ".join(json.dumps(str(a).replace('\\', '/')) for a in controller_args)
        head = re.sub(r'(\n(\s*)controller "[^"]*")',
                      lambda m: f'{m[1]}\n{m[2]}controllerArgs [ {quoted} ]', head, count=1)
    if supervisor:
        head = re.sub(r'\n\s*supervisor \S+', '', head)
        head = re.sub(r'(\n(\s*)controller "[^"]*")', r'\1\n\2supervisor TRUE', head, count=1)
    return world_text[:a] + head + world_text[b:]


def set_camera(world_text, width, height, noise=0.0):
    m = re.search(r'(DEF INSPECTION_ROBOT .*?extensionSlot \[\s*Camera \{)(.*?)(\n\s*\})',
                  world_text, re.S)
    if not m:
        sys.exit("could not find the robot Camera node")
    body = re.sub(r'\n\s*(width|height|noise) \S+', '', m.group(2))
    indent = re.search(r'\n(\s*)\S', body).group(1)
    body += f"\n{indent}width {width}\n{indent}height {height}"
    if noise > 0:
        body += f"\n{indent}noise {noise}"
    return world_text[:m.start(2)] + body + world_text[m.end(2):]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", required=True, choices=sorted(ROBOTS))
    ap.add_argument("--base", default="worlds/pharmaceutical_plant.wbt")
    ap.add_argument("--layout", default="docs/factory_scene/plant_layout.json")
    ap.add_argument("--out", required=True)
    ap.add_argument("--rooms", nargs="*", help="room codes; default is every room in --categories")
    ap.add_argument("--categories", nargs="*", default=["warehouse", "quarantine"])
    ap.add_argument("--height", type=float, help="marker centre height, default is the camera height")
    ap.add_argument("--edge-gap", type=float, default=0.05, help="gap between door edge and board")
    ap.add_argument("--camera", nargs=2, type=int, default=[640, 480], metavar=("W", "H"))
    ap.add_argument("--noise", type=float, default=0.0,
                    help="Camera noise field: sd of the pixel noise as a fraction of 255")
    ap.add_argument("--robot-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    ap.add_argument("--eval", action="store_true", help="set up the aruco_eval controller and a scan plan")
    ap.add_argument("--standoff", type=float, default=1.5, help="scan distance from the wall centre line")
    ap.add_argument("--pass", dest="pass_dist", type=float,
                    help="plan straight drives past the doors this far from the wall centre line, "
                         "instead of turns")
    ap.add_argument("--pass-length", type=float, default=3.5,
                    help="how far the drive runs on each side of the door centre")
    args = ap.parse_args()
    if not 0.0 <= args.noise <= 1.0:
        sys.exit("--noise must be between 0 and 1")

    os.chdir(ROOT)
    height = args.height if args.height is not None else round(CAMERA_MOUNTS[args.robot][2], 3)
    layout = json.load(open(args.layout))
    world = open(args.base).read()
    # take out markers from an earlier run, so they are replaced, not doubled
    world, n_old = re.subn(r'^Solid \{\n  translation [^\n]*\n  rotation [^\n]*\n  name "aruco_\d+"\n.*?^\}\n',
                           "", world, flags=re.S | re.M)
    if n_old:
        print(f"replacing {n_old} ArUco markers already in {args.base}")
    if 'name "aruco_' in world:
        sys.exit("base world already has markers, use the clean world as --base")
    robot_block(world, args.robot)
    walls = load_walls(world)
    if not walls:
        sys.exit("no wall_* SolidBox nodes found in the base world")

    rooms = [r for r in layout["rooms"]
             if (r["code"] in args.rooms if args.rooms else r["category"] in args.categories)]
    if args.rooms:
        missing = set(args.rooms) - {r["code"] for r in rooms}
        if missing:
            sys.exit(f"unknown room codes: {sorted(missing)}")
    rooms.sort(key=lambda r: r["code"])

    markers, scans, skipped, outside = [], [], [], []
    for room in rooms:
        found = doors_of(room, layout["doors"])
        if not found:
            sys.exit(f"{room['code']}: no door on its boundary")
        for door, (nx, ny) in found:
            # doors to the outside are never seen from inside (all named *_external*)
            if "external" in door["code"]:
                outside.append(door["code"])
                continue
            thick = None
            for side, along in (("low", door["lo"] - args.edge_gap - BOARD / 2),
                                ("high", door["hi"] + args.edge_gap + BOARD / 2)):
                wall, thick = wall_under(walls, door, along - BOARD / 2, along + BOARD / 2)
                if wall is None:
                    sys.exit(f"{door['code']} {side}: no wall behind the marker at {along:.3f}")
                off = thick / 2 + WALL_GAP + BOARD_THICK / 2
                if door["orientation"] == "h":
                    x, y = along, door["coord"] + ny * off
                else:
                    x, y = door["coord"] + nx * off, along
                # the readable side of the board is its local -x, turn it outwards
                yaw = math.atan2(-ny, -nx)
                markers.append({"id": len(markers), "room": room["code"], "door": door["code"],
                                "side": side, "wall": wall, "x": round(x, 4), "y": round(y, 4),
                                "z": height, "yaw": round(yaw, 6), "facing": [nx, ny]})
            if args.eval and args.pass_dist is not None:
                start, why = pass_start(walls, door, (nx, ny), args.pass_dist, args.pass_length,
                                        ROBOTS[args.robot]["radius"])
                if start is None:
                    skipped.append((door["code"], why))
                else:
                    scans.append({"room": room["code"], "door": door["code"], **start})
            elif args.eval:
                start, why = scan_start(walls, door, (nx, ny), args.standoff,
                                        ROBOTS[args.robot]["radius"], thick)
                if start is None:
                    skipped.append((door["code"], why))
                else:
                    scans.append({"room": room["code"], "door": door["code"], **start})

    for room in rooms:
        if not any(m["room"] == room["code"] for m in markers):
            print(f"WARNING: {room['code']} got no markers (only doors to the outside)")
    if len(markers) > 50:
        sys.exit(f"{len(markers)} markers but DICT_4X4_50 only has 50 ids")

    world = set_camera(world, *args.camera, noise=args.noise)
    stem = os.path.splitext(args.out)[0]
    world = edit_robot_header(world, args.robot, pose=args.robot_pose,
                              controller="aruco_eval" if args.eval else None,
                              supervisor=args.eval,
                              # path relative to the repo root, the controller resolves it
                              controller_args=["--plan", os.path.relpath(stem + "_scans.json", ROOT)]
                              if args.eval else None)
    world = world.rstrip("\n") + "\n" + "\n".join(
        marker_node(m["id"], m["x"], m["y"], m["z"], m["yaw"]) for m in markers) + "\n"

    with open(args.out, "w") as f:
        f.write(world)
    with open(stem + "_markers.json", "w") as f:
        json.dump({"world": args.out, "robot": args.robot, "marker_size": SIZE,
                   "markers": markers}, f, indent=1)
    ids_path = os.path.join(ROOT, "perception", "marker_ids.json")
    with open(ids_path, "w") as f:
        json.dump({str(m["id"]): m["room"] for m in markers}, f, indent=1)
    if args.eval:
        with open(stem + "_scans.json", "w") as f:
            plan = {"world": args.out, "robot": args.robot, "camera_noise": args.noise,
                    "settle_s": 1.0, "scans": scans}
            if args.pass_dist is not None:
                plan["speeds"] = [0.3, 0.6]   # m/s
            else:
                plan["rates"] = [0.5, 1.0]    # rad/s
            json.dump(plan, f, indent=1)
    write_textures(os.path.join(os.path.dirname(args.out) or ".", "textures"),
                   ids=[m["id"] for m in markers])

    print(f"robot {args.robot}, marker height {height} m, {len(markers)} markers, camera noise {args.noise}")
    for code in outside:
        print(f"no markers on {code}: it leads outside the building")
    for m in markers:
        print(f"id {m['id']:2d}  {m['room']:<4} {m['door']:<22} {m['side']:<4} "
              f"({m['x']:.3f}, {m['y']:.3f}, {m['z']:.2f})  facing {m['facing']}  on {m['wall']}")
    if args.eval:
        print(f"{len(scans)} door {'passes' if args.pass_dist is not None else 'scans'} planned")
        for s in scans:
            print(f"  {s['door']:<22} start ({s['x']:.2f}, {s['y']:.2f}) yaw "
                  f"{math.degrees(s['start_yaw']):6.1f} deg, {s['standoff']:.2f} m out, "
                  f"{s['wall_clearance']:.2f} m wall clearance")
        for door, why in skipped:
            print(f"  skipped {door}: {why}")
    print(f"wrote {args.out}, {stem}_markers.json, {ids_path}")


if __name__ == "__main__":
    main()
