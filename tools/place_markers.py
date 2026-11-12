"""Put ArUco markers beside storage-room doors and write a new world file.

Room and door positions come from docs/factory_scene/plant_layout.json and
the wall geometry from the base world. This only builds the world: the robot
never reads the layout or the marker positions, it just sees the markers.

Each door gets two markers, one on each side of the opening, on the outside
face of the wall at camera height. They have different ids that map to the
same room, so the marker map never averages two different places.

Outputs:
  - the new world file (base world + markers, base world is not modified)
  - controllers/turtlebot_controller/marker_ids.json   id -> room, for the robot
  - <world>_markers.json                               true marker poses, for evaluation only
  - marker textures in worlds/textures/

Example (run from the repo root):
  python tools/place_markers.py --rooms W01 --out worlds/aruco_door_test.wbt \\
      --robot-pose -28 11.5 3.14159
"""
import argparse
import json
import math
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CONTROLLER_DIR = os.path.join(ROOT, "controllers", "turtlebot_controller")
sys.path.insert(0, CONTROLLER_DIR)
from make_markers import BORDER, PX, SIZE, marker_node, write_textures  # noqa: E402

BOARD = SIZE * (PX + 2 * BORDER) / PX   # full board width including the white margin
BOARD_THICK = 0.002
WALL_GAP = 0.002                        # keep the board just off the wall surface
EPS = 1e-6

WALL_RE = re.compile(
    r'SolidBox \{\s*translation (\S+) (\S+) (\S+)\s*name "(wall_[^"]*)"\s*size (\S+) (\S+) (\S+)')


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


def set_camera(world_text, width, height):
    m = re.search(r'(DEF INSPECTION_ROBOT .*?extensionSlot \[\s*Camera \{)(.*?)(\n\s*\})',
                  world_text, re.S)
    if not m:
        sys.exit("could not find the robot Camera node")
    body = re.sub(r'\n\s*(width|height) \S+', '', m.group(2))
    indent = re.search(r'\n(\s*)\S', body).group(1)
    body += f"\n{indent}width {width}\n{indent}height {height}"
    return world_text[:m.start(2)] + body + world_text[m.end(2):]


def set_robot_pose(world_text, x, y, yaw):
    m = re.search(r'DEF INSPECTION_ROBOT \S+ \{\s*translation [^\n]*\n\s*rotation [^\n]*', world_text)
    if not m:
        sys.exit("could not find the robot translation/rotation")
    block = m.group(0)
    block = re.sub(r'translation [^\n]*', f'translation {x} {y} 0', block, count=1)
    block = re.sub(r'rotation [^\n]*', f'rotation 0 0 1 {yaw}', block, count=1)
    return world_text[:m.start()] + block + world_text[m.end():]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default="worlds/pharmaceutical_plant.wbt")
    ap.add_argument("--layout", default="docs/factory_scene/plant_layout.json")
    ap.add_argument("--out", required=True)
    ap.add_argument("--rooms", nargs="*", help="room codes; default is every room in --categories")
    ap.add_argument("--categories", nargs="*", default=["warehouse", "quarantine"])
    ap.add_argument("--height", type=float, default=0.15, help="marker centre height, match the camera")
    ap.add_argument("--edge-gap", type=float, default=0.05, help="gap between door edge and board")
    ap.add_argument("--camera", nargs=2, type=int, default=[640, 480], metavar=("W", "H"))
    ap.add_argument("--robot-pose", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    args = ap.parse_args()

    os.chdir(ROOT)
    layout = json.load(open(args.layout))
    world = open(args.base).read()
    if 'name "aruco_' in world:
        sys.exit("base world already has markers, use the clean world as --base")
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

    markers = []
    for room in rooms:
        found = doors_of(room, layout["doors"])
        if not found:
            sys.exit(f"{room['code']}: no door on its boundary")
        for door, (nx, ny) in found:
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
                # the board face we validated faces the board's local -x, point that outwards
                yaw = math.atan2(-ny, -nx)
                markers.append({"id": len(markers), "room": room["code"], "door": door["code"],
                                "side": side, "wall": wall, "x": round(x, 4), "y": round(y, 4),
                                "z": args.height, "yaw": round(yaw, 6),
                                "facing": [nx, ny]})

    if len(markers) > 50:
        sys.exit(f"{len(markers)} markers but DICT_4X4_50 only has 50 ids")

    world = set_camera(world, *args.camera)
    if args.robot_pose:
        world = set_robot_pose(world, *args.robot_pose)
    world = world.rstrip("\n") + "\n" + "\n".join(
        marker_node(m["id"], m["x"], m["y"], m["z"], m["yaw"]) for m in markers) + "\n"

    with open(args.out, "w") as f:
        f.write(world)
    truth_path = os.path.splitext(args.out)[0] + "_markers.json"
    with open(truth_path, "w") as f:
        json.dump({"world": args.out, "marker_size": SIZE, "markers": markers}, f, indent=1)
    ids_path = os.path.join(CONTROLLER_DIR, "marker_ids.json")
    with open(ids_path, "w") as f:
        json.dump({str(m["id"]): m["room"] for m in markers}, f, indent=1)
    write_textures(os.path.join(os.path.dirname(args.out) or ".", "textures"),
                   ids=[m["id"] for m in markers])

    for m in markers:
        print(f"id {m['id']:2d}  {m['room']:<4} {m['door']:<22} {m['side']:<4} "
              f"({m['x']:.3f}, {m['y']:.3f}, {m['z']:.2f})  facing {m['facing']}  on {m['wall']}")
    print(f"wrote {args.out}, {truth_path}, {ids_path}")


if __name__ == "__main__":
    main()
