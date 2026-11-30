# Make the factory layouts in config/factory_layouts.json and check they are reachable.
# Run from the project root: python3 tools/make_factory_layouts.py

import copy
import json
import re
import sys
from collections import deque
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from simulated_sensors.hotspot_generator import generate_hotspots

WORLD = ROOT / "worlds" / "pharmaceutical_plant_autonomous.wbt"
PLANT = ROOT / "docs" / "factory_scene" / "plant_layout.json"
MARKERS = ROOT / "perception" / "marker_ids.json"
FIELD = ROOT / "config" / "temperature_field.json"
LAYOUTS = ROOT / "config" / "factory_layouts.json"

FURNITURE_GROUPS = ["SHELVES_AND_STORAGE", "EQUIPMENT_AND_FURNITURE"]
ROBOT_CLEARANCE_M = 0.35   # robot half width plus margin
CHECK_SEEDS = range(1, 21)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def inside(x, y, rect):
    x_min, x_max, y_min, y_max = rect
    return x_min <= x <= x_max and y_min <= y <= y_max


def node_end(world, start):
    # end index of the node that starts at start
    depth = 0
    for i in range(world.index("{", start), len(world)):
        if world[i] == "{":
            depth += 1
        elif world[i] == "}":
            depth -= 1
            if depth == 0:
                return i + 1


def box(name, x, y, z, size_x, size_y, size_z, colour):
    return (f'SolidBox {{ translation {x:.3f} {y:.3f} {z:.3f} name "{name}" '
            f'size {size_x:.3f} {size_y:.3f} {size_z:.3f} appearance PBRAppearance {{ '
            f'baseColor {colour} roughness 1 metalness 0 }} }}\n')


# doors and signs

def door_rooms(door, rooms):
    # rooms that have this door on their edge
    codes = []
    for room in rooms:
        x_min, x_max, y_min, y_max = room["bounds"]
        if door["orientation"] == "h":
            on_edge = door["coord"] in (y_min, y_max) and x_min <= door["lo"] and door["hi"] <= x_max
        else:
            on_edge = door["coord"] in (x_min, x_max) and y_min <= door["lo"] and door["hi"] <= y_max
        if on_edge:
            codes.append(room["code"])
    return codes


def door_rect(door):
    # door opening as a rectangle
    if door["orientation"] == "h":
        return [door["lo"], door["hi"], door["coord"] - 0.1, door["coord"] + 0.1]
    return [door["coord"] - 0.1, door["coord"] + 0.1, door["lo"], door["hi"]]


def remove_marker(world, marker_id):
    # delete one ArUco sign
    name = world.index(f'name "aruco_{marker_id}"')
    start = world.rindex("Solid {", 0, name)
    return world[:start] + world[node_end(world, start):]


# furniture

def remove_furniture(world, rect):
    # delete furniture parts inside rect
    removed = 0
    for group in FURNITURE_GROUPS:
        i = world.index("children [", world.index(f"DEF {group} ")) + len("children [")
        while True:
            while world[i].isspace():
                i += 1
            if world[i] == "]":
                break
            end = node_end(world, i)
            match = re.search(r"translation ([-\d.e]+) ([-\d.e]+)", world[i:end])
            if match and inside(float(match.group(1)), float(match.group(2)), rect):
                world = world[:i] + world[end:]
                removed += 1
            else:
                i = end
    return world, removed


def furniture_nodes(item, number):
    # nodes for one new rack, pallet or cabinet
    x_min, x_max, y_min, y_max = item["bounds"]
    x, y = (x_min + x_max) / 2, (y_min + y_max) / 2
    size_x, size_y = x_max - x_min, y_max - y_min
    name = f'added_{item["kind"]}_{number}'
    if item["kind"] == "pallet":
        return box(name, x, y, 0.6, size_x, size_y, 1.2, ".6 .45 .3")
    if item["kind"] == "cabinet":
        return box(name, x, y, 0.8, size_x, size_y, 1.6, ".55 .6 .65")
    # rack: base, three boards and four posts
    text = box(name + "_base", x, y, 0.15, size_x, size_y, 0.3, ".72 .74 .76")
    for level, z in enumerate((0.35, 1.0, 1.65)):
        text += box(f"{name}_board_{level}", x, y, z, size_x, size_y, 0.07, ".72 .74 .76")
    for post_x in (x_min + 0.08, x_max - 0.08):
        for post_y in (y_min + 0.08, y_max - 0.08):
            text += box(f"{name}_post_{post_x:.2f}_{post_y:.2f}", post_x, post_y, 0.95, 0.09, 0.09, 1.9, ".2 .24 .28")
    return text


# hotspots

def in_open_room(spot, room_rects, open_rooms):
    for code in open_rooms:
        for rect in room_rects.get(code, []):
            if inside(spot["x_m"], spot["y_m"], rect):
                return True
    return False


def under_furniture(spot, obstacles, margin=0.3):
    for x_min, x_max, y_min, y_max in obstacles:
        if inside(spot["x_m"], spot["y_m"], [x_min - margin, x_max + margin, y_min - margin, y_max + margin]):
            return True
    return False


# reachability check

def wall_rects(world):
    rects = []
    for match in re.finditer(r'SolidBox \{\s*translation ([-\d.e]+) ([-\d.e]+) [-\d.e]+\s*'
                             r'name "(?:wall_\d+|site_boundary_\w+)"\s*size ([-\d.e]+) ([-\d.e]+)', world):
        x, y, size_x, size_y = map(float, match.groups())
        rects.append([x - size_x / 2, x + size_x / 2, y - size_y / 2, y + size_y / 2])
    return rects


def reachable_grid(rects, start, resolution=0.1):
    # breadth-first search from start, keeping clear of every rectangle
    x0, y0 = -56.5, -28.5
    blocked = np.zeros((1130, 570), dtype=bool)
    for x_min, x_max, y_min, y_max in rects:
        a = max(int((x_min - ROBOT_CLEARANCE_M - x0) / resolution), 0)
        b = int((x_max + ROBOT_CLEARANCE_M - x0) / resolution) + 1
        c = max(int((y_min - ROBOT_CLEARANCE_M - y0) / resolution), 0)
        d = int((y_max + ROBOT_CLEARANCE_M - y0) / resolution) + 1
        blocked[a:b, c:d] = True

    seen = np.zeros_like(blocked)
    first = (int((start[0] - x0) / resolution), int((start[1] - y0) / resolution))
    seen[first] = True
    queue = deque([first])
    while queue:
        i, j = queue.popleft()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < blocked.shape[0] and 0 <= b < blocked.shape[1]:
                if not blocked[a, b] and not seen[a, b]:
                    seen[a, b] = True
                    queue.append((a, b))

    def can_reach(x, y, within=0.5):
        # true if the robot can get within the given distance of (x, y)
        a, b = int((x - within - x0) / resolution), int((x + within - x0) / resolution) + 1
        c, d = int((y - within - y0) / resolution), int((y + within - y0) / resolution) + 1
        return bool(seen[max(a, 0):b, max(c, 0):d].any())
    return can_reach


def check_layout(name, world, closed_doors, new_plant, new_field, start):
    obstacles = new_field["random_hotspots"]["obstacles"]
    rects = wall_rects(world) + obstacles
    for door in closed_doors:
        rects.append(door_rect(door))
    can_reach = reachable_grid(rects, start)

    problems = []
    for room in new_plant["rooms"]:
        x_min, x_max, y_min, y_max = room["bounds"]
        centre_x, centre_y = (x_min + x_max) / 2, (y_min + y_max) / 2
        if not can_reach(centre_x, centre_y, within=min(x_max - x_min, y_max - y_min) / 2 - 0.5):
            problems.append(f"room {room['code']} cannot be reached")
    for spot in new_field["hotspots"]:
        if under_furniture(spot, obstacles):
            problems.append(f"fixed hotspot {spot['x_m']}, {spot['y_m']} is under furniture")
        elif not can_reach(spot["x_m"], spot["y_m"]):
            problems.append(f"fixed hotspot {spot['x_m']}, {spot['y_m']} cannot be reached")
    for seed in CHECK_SEEDS:
        for spot in generate_hotspots(new_field["random_hotspots"], seed):
            if not can_reach(spot["x_m"], spot["y_m"]):
                problems.append(f"seed {seed}: hotspot in {spot['room']} cannot be reached")
    if problems:
        raise SystemExit(f"{name} failed the check:\n  " + "\n  ".join(problems))


# main

def main():
    world = WORLD.read_text(encoding="utf-8")
    plant = read_json(PLANT)
    markers = read_json(MARKERS)
    field = read_json(FIELD)
    layouts = read_json(LAYOUTS)

    for name, layout in layouts.items():
        open_rooms = layout["open_rooms"]

        # close the doors of closed rooms and every door to the outside
        closed_doors = []
        for door in plant["doors"]:
            if "external" in door["code"]:
                closed_doors.append(door)
                continue
            for code in door_rooms(door, plant["rooms"]):
                if code not in open_rooms:
                    closed_doors.append(door)
                    break

        # keep only the signs of open rooms
        new_world = world
        kept_markers = {}
        for marker_id, room in markers.items():
            if room in open_rooms:
                kept_markers[marker_id] = room
            else:
                new_world = remove_marker(new_world, marker_id)

        # change furniture and update hotspot obstacles
        new_field = copy.deepcopy(field)
        settings = new_field["random_hotspots"]
        removed_parts = 0
        for rect in layout["remove"]:
            new_world, count = remove_furniture(new_world, rect)
            removed_parts += count
            kept = []
            for o in settings["obstacles"]:
                if not inside((o[0] + o[1]) / 2, (o[2] + o[3]) / 2, rect):
                    kept.append(o)
            settings["obstacles"] = kept
        added = ""
        for number, item in enumerate(layout["add"]):
            added += furniture_nodes(item, number)
            settings["obstacles"].append(item["bounds"])

        # use this layout's temperature field
        field_path = f"config/factory_layouts/{name}/temperature_field.json"
        new_world = new_world.replace(
            'controller "environment_supervisor"',
            f'controller "environment_supervisor"\n  controllerArgs [ "--field" "{field_path}" ]', 1)
        new_world += "\n" + added
        for door in closed_doors:
            x_min, x_max, y_min, y_max = door_rect(door)
            new_world += box(f'closed_{door["code"]}', (x_min + x_max) / 2, (y_min + y_max) / 2, 1.4,
                             x_max - x_min, y_max - y_min, 2.8, ".78 .82 .84")

        # evaluation only expects the open rooms
        new_plant = copy.deepcopy(plant)
        new_plant["rooms"] = [room for room in plant["rooms"] if room["code"] in open_rooms]
        new_plant["doors"] = [door for door in plant["doors"] if door not in closed_doors]

        # hotspots only in open rooms
        settings["rooms_in_use"] = [code for code in settings["rooms_in_use"] if code in open_rooms]
        new_field["hotspots"] = [spot for spot in field["hotspots"]
                                 if in_open_room(spot, settings["rooms"], open_rooms)]

        check_layout(name, new_world, closed_doors, new_plant, new_field, plant["robot_start"])

        folder = ROOT / "config" / "factory_layouts" / name
        folder.mkdir(parents=True, exist_ok=True)
        (ROOT / "worlds" / f"factory_{name}.wbt").write_text(new_world, encoding="utf-8")
        write_json(folder / "plant_layout.json", new_plant)
        write_json(folder / "marker_ids.json", kept_markers)
        write_json(folder / "temperature_field.json", new_field)
        print(f"{name}: {len(open_rooms)} open rooms, {len(closed_doors)} doors closed, "
              f"{removed_parts} furniture parts removed, {len(layout['add'])} items added, "
              f"{len(kept_markers)} signs kept - check passed")


if __name__ == "__main__":
    main()
