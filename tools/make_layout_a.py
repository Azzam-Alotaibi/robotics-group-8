# build layout_a: 11 rooms

import copy
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.make_factory_layouts import (box, check_layout, furniture_nodes, in_open_room, inside, node_end, read_json,
                                        remove_furniture, write_json)

WORLD = ROOT / "worlds" / "pharmaceutical_plant_autonomous.wbt"
PLANT = ROOT / "docs" / "factory_scene" / "plant_layout.json"
MARKERS = ROOT / "perception" / "marker_ids.json"
FIELD = ROOT / "config" / "temperature_field.json"
NAME = "layout_a"

WALL_M = 0.18
# corridor ends (x) and its south and north walls (y), in metres
WEST, EAST = -40.0, 25.0
CORRIDOR = (10.0, 13.0)
TOP_ROOMS = ["W01", "W02", "W03", "W04", "W05", "SEC"]
TOP_DOORS = ["W01_entry", "W02_entry", "W03_entry", "W04_entry", "W05_entry", "secure_store_entry"]
SIDE_ROOMS = [("RCV", "RCV_internal"), ("RTN", "RTN_internal"), ("REJ", "REJ_internal"),
              ("CTS", "CTS_internal"), ("ARC", "ARC_internal")]
START = (-37.0, 11.5, 0.0)
GROUPS = ["FLOORS_AND_WALLS", "LABELS_AND_ROUTES", "SHELVES_AND_STORAGE", "EQUIPMENT_AND_FURNITURE"]
NUMBER = r"[-+]?[\d.]+(?:e[-+]?\d+)?"

SAM = [-39.0, -35.0, 17.0, 21.0]
REMOVE = [[-10.0, -9.0, 15.8, 21.2], [18.3, 19.3, 15.8, 21.2], SAM]
ADD = [{"kind": "pallet", "bounds": [-39.9, -38.7, 13.1, 14.3]},
       {"kind": "pallet", "bounds": [22.6, 23.8, 14.2, 15.4]},
       {"kind": "pallet", "bounds": [-50.9, -50.3, 5.6, 6.2]},
       {"kind": "cabinet", "bounds": [48.6, 49.6, 5.6, 6.6]},
       {"kind": "pallet", "bounds": [-27.9, -26.7, 13.1, 14.3]},
       {"kind": "pallet", "bounds": [-50.9, -49.7, 10.1, 11.3]},
       {"kind": "pallet", "bounds": [-50.9, -50.3, 1.1, 1.7]},
       {"kind": "cabinet", "bounds": [46.4, 47.6, 1.1, 1.7]}]

def door_centre(door):
    mid = (door["lo"] + door["hi"]) / 2
    if door["orientation"] == "h":
        return mid, door["coord"]
    return door["coord"], mid

def side_moves(plant):
    rooms = {room["code"]: room for room in plant["rooms"]}
    doors = {door["code"]: door for door in plant["doors"]}
    moves = {}
    left = WEST
    for code, door_code in SIDE_ROOMS:
        x_min, x_max, y_min, y_max = rooms[code]["bounds"]
        cx, cy = (x_min + x_max) / 2, (y_min + y_max) / 2
        turn = math.pi / 2 if doors[door_code]["coord"] == x_max else -math.pi / 2
        width, depth = y_max - y_min, x_max - x_min
        new_bounds = [left, left + width, CORRIDOR[0] - depth, CORRIDOR[0]]
        ncx, ncy = left + width / 2, CORRIDOR[0] - depth / 2

        def move(x, y, cx=cx, cy=cy, ncx=ncx, ncy=ncy, turn=turn):
            u, v = x - cx, y - cy
            c, s = round(math.cos(turn)), round(math.sin(turn))
            return ncx + c * u - s * v, ncy + s * u + c * v

        moves[code] = {"move": move, "turn": turn, "old": rooms[code]["bounds"], "new": new_bounds}
        left += width
    return moves, left

def move_rect(rect, room):
    x1, y1 = room["move"](rect[0], rect[2])
    x2, y2 = room["move"](rect[1], rect[3])
    return [round(min(x1, x2), 3), round(max(x1, x2), 3), round(min(y1, y2), 3), round(max(y1, y2), 3)]

def room_of(x, y, moves, margin=0.05):
    for code, room in moves.items():
        x_min, x_max, y_min, y_max = room["old"]
        if x_min - margin <= x <= x_max + margin and y_min - margin <= y <= y_max + margin:
            return code
    return None

def in_top_row(x, y):
    return WEST <= x <= EAST and CORRIDOR[1] <= y <= 22.1

def move_node(text, room):
    header_end = text.find("children [")
    if header_end < 0:
        header_end = len(text)
    found = re.search(rf"translation ({NUMBER}) ({NUMBER}) ({NUMBER})", text[:header_end])
    x, y = room["move"](float(found.group(1)), float(found.group(2)))
    new_text = (text[:found.start()] + f"translation {x:.4f} {y:.4f} {found.group(3)}" + text[found.end():])
    header_end = new_text.find("children [")
    if header_end < 0:
        header_end = len(new_text)
    turn = re.search(rf"rotation ({NUMBER}) ({NUMBER}) ({NUMBER}) ({NUMBER})", new_text[:header_end])
    if turn:
        angle = float(turn.group(4)) * (1 if float(turn.group(3)) > 0 else -1) + room["turn"]
        return new_text[:turn.start()] + f"rotation 0 0 1 {angle:.6f}" + new_text[turn.end():]
    line_end = new_text.index("\n", found.start())
    indent = re.search(r"\n(\s*)translation", new_text)
    spaces = indent.group(1) if indent else " "
    return new_text[:line_end] + f"\n{spaces}rotation 0 0 1 {room['turn']:.6f}" + new_text[line_end:]

def rebuild_group(world, group, moves):
    i = world.index("children [", world.index(f"DEF {group} ")) + len("children [")
    while True:
        while world[i].isspace():
            i += 1
        if world[i] == "]":
            return world
        end = node_end(world, i)
        node = world[i:end]
        name = re.search(r'name "([^"]*)"', node)
        name = name.group(1) if name else ""
        found = re.search(rf"translation ({NUMBER}) ({NUMBER})", node)
        if not found:
            i = end
            continue
        x, y = float(found.group(1)), float(found.group(2))
        code = room_of(x, y, moves)
        if name.startswith("wall_") or "lintel" in name or name.endswith("_route") or name.startswith("SAM_"):
            new_node = ""
        elif code is not None:
            new_node = move_node(node, moves[code])
        elif in_top_row(x, y):
            new_node = node
        elif name.startswith("route_arrow") and WEST < x < EAST and CORRIDOR[0] < y < CORRIDOR[1]:
            new_node = node
        else:
            new_node = ""
        world = world[:i] + new_node + world[end:]
        i += len(new_node)

def cut_door(rects, door):
    cx, cy = door_centre(door)
    gap = (door["hi"] - door["lo"]) / 2
    result = []
    for x_min, x_max, y_min, y_max in rects:
        if door["orientation"] == "h" and y_min - 0.01 <= cy <= y_max + 0.01 and x_max - x_min > y_max - y_min:
            for a, b in ((x_min, min(x_max, cx - gap)), (max(x_min, cx + gap), x_max)):
                if b - a > 0.01:
                    result.append([a, b, y_min, y_max])
        elif door["orientation"] == "v" and x_min - 0.01 <= cx <= x_max + 0.01 and y_max - y_min > x_max - x_min:
            for a, b in ((y_min, min(y_max, cy - gap)), (max(y_min, cy + gap), y_max)):
                if b - a > 0.01:
                    result.append([x_min, x_max, a, b])
        else:
            result.append([x_min, x_max, y_min, y_max])
    return result

def make_walls(world, moves, doors):
    half = WALL_M / 2
    rects = []
    for match in re.finditer(rf'SolidBox \{{\s*translation ({NUMBER}) ({NUMBER}) {NUMBER}\s*'
                             rf'name "wall_\d+"\s*size ({NUMBER}) ({NUMBER})', world):
        x, y, size_x, size_y = map(float, match.groups())
        if size_x > size_y and abs(y - CORRIDOR[1]) < 0.2:
            continue
        if size_y > size_x and abs(x - 21) < 0.2 and 18 <= y <= 22:
            continue
        if inside(x, y, SAM):
            continue
        x_min, x_max = max(x - size_x / 2, WEST - half), min(x + size_x / 2, EAST + half)
        y_min, y_max = max(y - size_y / 2, CORRIDOR[1] - half), min(y + size_y / 2, 22 + half)
        if x_max - x_min > 0.01 and y_max - y_min > 0.01:
            rects.append([x_min, x_max, y_min, y_max])
    rects += [[WEST - half, EAST + half, CORRIDOR[1] - half, CORRIDOR[1] + half],
              [21 - half, 21 + half, 18, 22]]
    rects += [[WEST - half, WEST + half, CORRIDOR[0], CORRIDOR[1]],
              [EAST - half, EAST + half, CORRIDOR[0], CORRIDOR[1]],
              [WEST - half, EAST + half, CORRIDOR[0] - half, CORRIDOR[0] + half]]
    for room in moves.values():
        x_min, x_max, y_min, y_max = room["new"]
        rects += [[x_min - half, x_max + half, y_min - half, y_min + half],
                  [x_min - half, x_min + half, y_min, y_max],
                  [x_max - half, x_max + half, y_min, y_max]]
    for door in doors:
        rects = cut_door(rects, door)
    text = ""
    for number, (x_min, x_max, y_min, y_max) in enumerate(rects):
        text += box(f"wall_{number + 1}", (x_min + x_max) / 2, (y_min + y_max) / 2, 1.4,
                    x_max - x_min, y_max - y_min, 2.8, ".78 .82 .84")
    for door in doors:
        cx, cy = door_centre(door)
        width = door["hi"] - door["lo"]
        along, across = (width, 0.22) if door["orientation"] == "h" else (0.22, width)
        text += box(f'{door["code"]}_lintel', cx, cy, 2.55, along, across, 0.22, ".74 .52 .2")
    return text

def new_doors(plant, moves):
    doors = {door["code"]: door for door in plant["doors"]}
    result = []
    for code in TOP_DOORS:
        result.append(dict(doors[code]))
    for room_code, door_code in SIDE_ROOMS:
        door = doors[door_code]
        x, _ = moves[room_code]["move"](*door_centre(door))
        width = door["hi"] - door["lo"]
        result.append({"code": door_code, "orientation": "h", "coord": CORRIDOR[0],
                       "lo": round(x - width / 2, 3), "hi": round(x + width / 2, 3)})
    return result


def move_markers(world, markers, moves):
    for marker_id, room_code in markers.items():
        if room_code not in moves:
            continue
        name = world.index(f'name "aruco_{marker_id}"')
        start = world.rindex("Solid {", 0, name)
        end = node_end(world, start)
        world = world[:start] + move_node(world[start:end], moves[room_code]) + world[end:]
    return world

def main():
    world = WORLD.read_text(encoding="utf-8")
    plant = read_json(PLANT)
    markers = read_json(MARKERS)
    field = read_json(FIELD)
    moves, bottom_end = side_moves(plant)
    doors = new_doors(plant, moves)

    for rect in REMOVE:
        world, _ = remove_furniture(world, rect)
    for group in GROUPS:
        world = rebuild_group(world, group, moves)
    world = move_markers(world, markers, moves)

    added = ""
    for number, item in enumerate(ADD):
        x, y = (item["bounds"][0] + item["bounds"][1]) / 2, (item["bounds"][2] + item["bounds"][3]) / 2
        code = room_of(x, y, moves)
        if code is not None:
            item = dict(item, bounds=move_rect(item["bounds"], moves[code]))
        elif not in_top_row(x, y):
            continue
        added += furniture_nodes(item, number)

    robot = world.index("DEF INSPECTION_ROBOT")
    head = world[robot:world.index("extensionSlot [", robot)]
    new_head = re.sub(r"translation (\S+) (\S+) (\S+)", rf"translation {START[0]} {START[1]} \3", head, count=1)
    new_head = re.sub(r"rotation [^\n]*", f"rotation 0 0 1 {START[2]}", new_head, count=1)
    world = world.replace(head, new_head, 1)
    world = re.sub(r"position \S+ \S+ (\S+)", rf"position {START[0]} {START[1]} \1", world, count=1)
    world = world.replace('controller "environment_supervisor"',
                          'controller "environment_supervisor"\n  controllerArgs [ "--field" '
                          f'"config/factory_layouts/{NAME}/temperature_field.json" ]', 1)
    world = world.rstrip("\n") + "\n" + added + make_walls(
        WORLD.read_text(encoding="utf-8"), moves, doors)

    new_plant = copy.deepcopy(plant)
    new_plant["robot_start"] = [START[0], START[1], plant["robot_start"][2]]
    rooms = []
    for room in plant["rooms"]:
        if room["code"] in moves:
            room = dict(room, bounds=moves[room["code"]]["new"],
                        goal=[round(v, 3) for v in moves[room["code"]]["move"](*room["goal"])])
        elif room["code"] not in TOP_ROOMS:
            continue
        rooms.append(room)
    new_plant["rooms"] = rooms
    new_plant["doors"] = doors
    new_field = copy.deepcopy(field)
    settings = new_field["random_hotspots"]
    kept = TOP_ROOMS + list(moves)
    settings["rooms_in_use"] = [code for code in settings["rooms_in_use"] if code in kept]
    for code in moves:
        settings["rooms"][code] = [move_rect(rect, moves[code]) for rect in settings["rooms"][code]]
    settings["rooms"]["W01"] = [[WEST, -28.0, 13.0, 21.0]]
    obstacles = []
    furniture = [o for o in settings["obstacles"]
                 if not any(inside((o[0] + o[1]) / 2, (o[2] + o[3]) / 2, rect) for rect in REMOVE)]
    for rect in furniture + [item["bounds"] for item in ADD]:
        x, y = (rect[0] + rect[1]) / 2, (rect[2] + rect[3]) / 2
        code = room_of(x, y, moves)
        if code is not None:
            obstacles.append(move_rect(rect, moves[code]))
        elif in_top_row(x, y):
            obstacles.append(rect)
    settings["obstacles"] = obstacles
    spots = []
    for spot in field["hotspots"]:
        code = room_of(spot["x_m"], spot["y_m"], moves)
        if code is not None:
            spot = dict(spot)
            spot["x_m"], spot["y_m"] = [round(v, 3) for v in moves[code]["move"](spot["x_m"], spot["y_m"])]
        elif not in_open_room(spot, field["random_hotspots"]["rooms"], TOP_ROOMS):
            continue
        spots.append(spot)
    new_field["hotspots"] = spots
    # check every room, the fixed hotspots and 20 random hotspot seeds can be reached
    check_layout(NAME, world, [], new_plant, new_field, START[:2])

    folder = ROOT / "config" / "factory_layouts" / NAME
    folder.mkdir(parents=True, exist_ok=True)
    (ROOT / "worlds" / f"factory_{NAME}.wbt").write_text(world, encoding="utf-8")
    write_json(folder / "plant_layout.json", new_plant)
    write_json(folder / "marker_ids.json", markers)
    write_json(folder / "temperature_field.json", new_field)
    print(f"{NAME}: {len(rooms)} rooms, {len(doors)} doors, "
          f"{len(markers)} signs, bottom row ends at x = {bottom_end} - check passed")


if __name__ == "__main__":
    main()