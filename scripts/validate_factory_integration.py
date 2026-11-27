"""Static preservation and conservative spawn checks. Run from repository root."""
import ast
import json
import math
from pathlib import Path
import re
import subprocess
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


def baseline(ref, path):
    return subprocess.check_output(['git', 'show', f'{ref}:{path}'])


def preserved_text(ref, path):
    # Git blobs use LF; Windows working trees may use CRLF.
    return Path(path).read_text(encoding='utf-8') == baseline(ref, path).decode('utf-8').replace('\r\n', '\n')


factory_ref = '403badaff1a1cf63c90efefd41103a7199eb235d'
letian_ref = 'd1ec416dca69ba4e67ef13827fa780092fea6edb'
world_path = 'worlds/pharmaceutical_plant.wbt'
world = Path(world_path).read_text()
old = baseline(factory_ref, world_path).decode()
# Apart from robot integration, allow only the ten unsupported cone colliders
# to become enclosing cylinders. Visible cone geometry must stay unchanged.
assert old.count('boundingObject Cone { bottomRadius') == 10
assert 'boundingObject Cone' not in world
old = old.replace('boundingObject Cone { bottomRadius',
                  'boundingObject Cylinder { radius')
def environment(text):
    # Compare every complete environment node independently of Group nesting,
    # indentation and order. Node contents, including transforms, must match.
    text = text.split('DEF INSPECTION_ROBOT')[0]
    nodes = []
    pattern = r'^[ \t]*(WorldInfo|Viewpoint|TexturedBackground|TexturedBackgroundLight|Floor|SolidBox|Solid) \{'
    cursor = 0
    for match in re.finditer(pattern, text, re.M):
        if match.start() < cursor:
            continue
        depth = 1
        end = match.end()
        while depth:
            depth += (text[end] == '{') - (text[end] == '}')
            end += 1
        nodes.append('\n'.join(line.strip() for line in text[match.start():end].splitlines()))
        cursor = end
    return sorted(nodes)


assert environment(world) == environment(old)
assert 'DEF ENVIRONMENT Group {' in world
assert 'DEF FLOORS_AND_WALLS Solid {\n      name "floors_and_walls"\n      locked TRUE\n      children [' in world
for name in ['LABELS_AND_ROUTES',
             'SHELVES_AND_STORAGE', 'EQUIPMENT_AND_FURNITURE']:
    assert f'DEF {name} Group {{' in world
for path in subprocess.check_output(['git', 'ls-tree', '-r', '--name-only', factory_ref,
                                     'worlds/factory_textures']).decode().splitlines():
    assert Path(path).read_bytes() == baseline(factory_ref, path), path
layout_path = 'docs/factory_scene/plant_layout.json'
layout = json.loads(Path(layout_path).read_text())
old_layout = json.loads(baseline(factory_ref, layout_path))
assert layout.pop('robot_start') == [-34, -13.5, 0.0975]
old_layout.pop('robot_start')
current_robot = layout.pop('robot_configuration')
assert current_robot == {
    'model':'Pioneer3dx','controller':'robot_interface',
    'wheel_radius_m':.0975,'axle_length_m':.33,'navigation_radius_m':.32,
    'manual_speed_m_s':.12,'manual_angular_speed_rad_s':.5,
    'autonomous_speed_m_s':.3,'autonomous_angular_speed_rad_s':.6}
assert old_layout.pop('robot_configuration')['model'] == 'FactoryInspectionRobot'
assert layout == old_layout
for path in ['controllers/sensor_check/sensor_check.py', 'docs/letian-handoff.txt']:
    assert preserved_text(letian_ref, path), path
# Preserve the robot/device contract while allowing reviewed controller features.
controller = Path('controllers/robot_interface/robot_interface.py').read_text()
tree = ast.parse(controller)
constants = {node.targets[0].id: ast.literal_eval(node.value) for node in tree.body
             if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
             and node.targets[0].id in ('WHEEL_RADIUS', 'AXLE_LENGTH')}
assert constants == {'WHEEL_RADIUS': .0975, 'AXLE_LENGTH': .33}
for name in ('lidar', 'camera', 'left wheel sensor', 'right wheel sensor', 'left wheel', 'right wheel'):
    assert f'"{name}"' in controller, name
assert not any(isinstance(node, ast.Name) and node.id == 'Supervisor' for node in ast.walk(tree))
small_world = Path('worlds/temperature_mapping.wbt').read_text()
assert 'Pioneer3dx {' in small_world and 'controller "robot_interface"' in small_world
for path in Path('data/samples').glob('*.jsonl'):
    assert preserved_text(letian_ref, path.as_posix()), str(path)
assert preserved_text(factory_ref, 'worlds/robotics.wbt')
for path in Path('controllers').rglob('*.py'):
    ast.parse(path.read_text(), filename=str(path))
robot = world.split('DEF INSPECTION_ROBOT')[1]
assert 'Pioneer3dx {' in robot and 'controller "robot_interface"' in robot
assert 'translation -34 -13.5 0.0975' in robot
assert 'translation 0.15 0 0.25' in robot and 'translation 0 0 0.3' in robot
from integration.safety_scan import SAFETY_MOUNT
for scene in ('temperature_mapping','inspection_demo','inspection_demo_autonomous',
              'pharmaceutical_plant','pharmaceutical_plant_autonomous'):
    text=Path(f'worlds/{scene}.wbt').read_text()
    mount=re.search(r'Lidar\s*\{\s*translation\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+name "safety lidar"',text)
    assert mount is not None, f'Missing low-obstacle scan: {scene}'
    assert tuple(map(float,mount.groups()))==SAFETY_MOUNT, f'Safety lidar extrinsics: {scene}'
    safety=text[mount.start():text.index('}',mount.start())]
    assert 'horizontalResolution 360' in safety and 'fieldOfView 6.283185307179586' in safety, scene

# Factory SolidBox nodes are unrotated boxes inside untransformed Groups. Use their XY
# rectangles at all heights, conservatively including overhead lintels.
# Cylinders use bounding spheres, also conservative for rotations.
nearest = (float('inf'), '')
count = 0
for match in re.finditer(r'^[ \t]*(SolidBox|Solid) \{', world, re.M):
    start = match.end(); depth = 1; end = start
    while depth:
        depth += (world[end] == '{') - (world[end] == '}')
        end += 1
    node = world[start:end - 1]
    pos = re.search(r'translation\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', node)
    if not pos:
        raise AssertionError('Missing position')
    x, y, z = map(float, pos.groups())
    name = re.search(r'name "([^"]+)"', node).group(1)
    if match[1] == 'SolidBox':
        assert 'rotation ' not in node
        sx, sy, sz = map(float, re.search(r'size\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)', node).groups())
        distance = math.hypot(max(abs(x + 34) - sx / 2, 0),
                              max(abs(y + 13.5) - sy / 2, 0))
    elif 'boundingObject' in node:
        shape = node.split('boundingObject')[1]
        radius = float(re.search(r'(?:radius|bottomRadius) ([\d.]+)', shape)[1])
        height = float(re.search(r'height ([\d.]+)', shape)[1])
        distance = math.hypot(x + 34, y + 13.5) - math.hypot(radius, height / 2)
    else:
        continue  # Decorative solids without collision geometry.
    count += 1
    nearest = min(nearest, (distance, name))
assert nearest[0] > 0.35, nearest
print(json.dumps({'collision_shapes_checked': count, 'nearest_shape': nearest[1],
                  'spawn_center_clearance_m': nearest[0],
                  'robot_envelope_radius_m': 0.35,
                  'envelope_clearance_m': nearest[0] - 0.35,
                  'preservation_and_python_syntax': 'passed',
                  'controller_device_and_geometry_contract': 'passed'}, indent=2))
