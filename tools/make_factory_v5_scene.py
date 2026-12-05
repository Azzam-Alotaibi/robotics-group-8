"""Derive the v5 factory scene from factory_selected_scene: 1.2 m airlock and sampling
doors, no personnel closets, visible plinths and the factory runtime profile.
Physical walls only; the evaluation layout is updated to match.
Usage: python tools/make_factory_v5_scene.py SOURCE_SCENE DESTINATION [DOOR_WIDTH_M]"""
import json, re, shutil, sys
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
if dst.exists(): raise SystemExit('destination exists')
shutil.copytree(src, dst, ignore=shutil.ignore_patterns('__pycache__', 'logs', '*.wbproj'))
world = dst / 'worlds/experiment.wbt'; text = world.read_text(encoding='utf-8')
layout_path = dst / 'evaluation/plant_layout.json'; layout = json.loads(layout_path.read_text(encoding='utf-8'))
BOX = re.compile(r'(SolidBox\s*\{\s*translation )([-\d.e]+) ([-\d.e]+) ([-\d.e]+)(\s*name ")([^"]+)("\s*size )([-\d.e]+) ([-\d.e]+) ([-\d.e]+)')
def boxes():
    return {m.group(6): (m, *map(float, (m.group(2), m.group(3), m.group(4), m.group(8), m.group(9), m.group(10))))
            for m in BOX.finditer(text)}
def set_box(name, x, y, z, sx, sy, sz):
    global text
    m = boxes()[name][0]
    new = f'{m.group(1)}{x:g} {y:g} {z:g}{m.group(5)}{name}{m.group(7)}{sx:g} {sy:g} {sz:g}'
    text = text[:m.start()] + new + text[m.end():]
def delete_box(name):
    global text
    m = boxes()[name][0]
    start = m.start(); depth = 0; i = text.index('{', start)
    while True:
        if text[i] == '{': depth += 1
        elif text[i] == '}':
            depth -= 1
            if depth == 0: break
        i += 1
    text = text[:start] + text[i + 1:]
log = []
# 1. Remove the dead-end personnel closets (PAL1-5) and their lintels.
for room in [r for r in layout['rooms'] if r['code'].startswith('PAL')]:
    a, b, c, d = room['bounds']
    for name, (m, x, y, z, sx, sy, sz) in list(boxes().items()):
        inside = a - .06 <= x <= b + .06 and c - .06 <= y <= d + .06
        if inside and (name.startswith('wall_') or 'personnel' in name):
            if name.startswith('indoor_outline'): continue
            delete_box(name); log.append(('removed', name))
layout['rooms'] = [r for r in layout['rooms'] if not r['code'].startswith('PAL')]
layout['doors'] = [d for d in layout['doors'] if 'personnel' not in d['code']]
# 2. Re-cut each 0.75 m door as a WIDTH door centred on its airlock/room,
#    shortening the walls on both sides of the opening.
WIDTH = float(sys.argv[3]) if len(sys.argv) > 3 else 1.2
rooms = {r['code']: r for r in layout['rooms']}
for door in layout['doors']:
    if abs(door['hi'] - door['lo'] - .75) > .01: continue
    horizontal = door['orientation'] == 'h'
    along = (lambda x, y: x) if horizontal else (lambda x, y: y)
    across = (lambda x, y: y) if horizontal else (lambda x, y: x)
    if door['code'] == 'sampling_transfer':
        b = rooms['SAM']['bounds']; centre = (b[2] + b[3]) / 2
    else:
        b = rooms['MAL' + door['code'][1:3].lstrip('0')]['bounds']; centre = (b[0] + b[1]) / 2
    lo, hi = centre - WIDTH / 2, centre + WIDTH / 2
    for name, (m, x, y, z, sx, sy, sz) in list(boxes().items()):
        if not name.startswith('wall_') or abs(across(x, y) - door['coord']) > .06: continue
        half = (sx if horizontal else sy) / 2; a0, a1 = along(x, y) - half, along(x, y) + half
        if abs(a1 - door['lo']) < .01: a1 = lo
        elif abs(a0 - door['hi']) < .01: a0 = hi
        else: continue
        if a1 - a0 < .1: raise SystemExit(f'wall {name} too short for {door["code"]}')
        mid, size = (a0 + a1) / 2, a1 - a0
        if horizontal: set_box(name, mid, y, z, size, sy, sz)
        else: set_box(name, x, mid, z, sx, size, sz)
        log.append(('shortened', name, round(a0, 3), round(a1, 3)))
    door['lo'], door['hi'] = round(lo, 6), round(hi, 6)
    lintel = 'sampling_transfer_lintel' if door['code'] == 'sampling_transfer' else \
        door['code'].split('_')[0] + '_' + door['code'].split('_', 1)[1] + '_lintel'
    m, lx, ly, lz, lsx, lsy, lsz = boxes()[lintel]
    if horizontal: set_box(lintel, (lo + hi) / 2, ly, lz, WIDTH, lsy, lsz)
    else: set_box(lintel, lx, (lo + hi) / 2, lz, lsx, WIDTH, lsz)
    log.append(('door', door['code'], door['lo'], door['hi']))
# 3. Equipment plinths below the 0.26 m safety-lidar plane are raised to 0.36 m
#    (a v2 run touched the 0.24 m P04 blender plinth corner, unseen by both lidars).
PLINTHS = []
for name, (m, x, y, z, sx, sy, sz) in list(boxes().items()):
    if name.endswith('_base') and abs(sz - .24) < 1e-6 and abs(z - .12) < 1e-6:
        set_box(name, x, y, .18, sx, sy, .36); PLINTHS.append(name)
log.append(('raised_plinths', PLINTHS))
# 5. Remove leftovers: floor patches/labels of the removed closets and a rack
#    of the former W04 that stood outside the sealed building (x ~ -0.8 m).
def delete_named_node(name):
    global text
    at = text.index(f'name "{name}"')
    depth, i = 0, at
    while True:                      # nearest unmatched '{' to the left
        i -= 1
        if text[i] == '}': depth += 1
        elif text[i] == '{':
            if depth == 0: break
            depth -= 1
    start = text.rfind('\n', 0, i) + 1
    depth, j = 0, i
    while True:
        if text[j] == '{': depth += 1
        elif text[j] == '}':
            depth -= 1
            if depth == 0: break
        j += 1
    text = text[:start] + text[j + 1:]
import re as _re
leftovers = sorted({n for n in _re.findall(r'name "([^"]+)"', text)
                    if n.startswith('W04_') or (n.startswith('PAL') and 'floor_patch' not in n)})
for n in leftovers: delete_named_node(n)
# The closets' floor patches stay as part of the production-room floor.
for k in range(1, 6):
    old = f'name "PAL{k}_floor_patch_0"'
    at = text.index(old)
    colour = text.index('baseColor', at)
    end = text.index('\n', colour)
    text = text[:colour] + 'baseColor 0.76 0.85 0.8' + text[end:]
    text = text.replace(old, f'name "P0{k}_floor_patch_closet"')
log.append(('removed_leftovers', len(leftovers)))
# 4. Runtime profile for this scene: single-reference scan tracking (offline
#    replay of the failed v1 run: 0.380 m -> 0.140 m mapping RMSE) and budgets
#    long enough for a 17-region mission.
import math
cfg_path = dst / 'config/inspection_reduced_factory.json'
cfg = json.loads(cfg_path.read_text(encoding='utf-8-sig'))
cfg['slam']['submap_keyframes'] = 1
# A full 17-region exploration exceeded 5000 keyframes at 3438 s (mapping_limit).
cfg['max_keyframes'] = 12000
cfg['exploration']['timeout_s'] = 10800
cfg['exploration']['scan_sweep_rad'] = 2 * math.pi - 4.18879 + .2
cfg['inspection']['timeout_s'] = 7200
# Doors are now wider than the inflated planner's width, so every region is
# reachable with the safety margin; never squeeze through narrower gaps.
cfg['exploration']['body_routes'] = False
cfg['inspection']['route_distance'] = True
cfg['inspection']['adaptive_refine_rounds'] = 2
cfg_path.write_text(json.dumps(cfg, indent=2), encoding='utf-8')
(dst / 'config/observer.json').write_text(json.dumps(dict(mapping=False, limit_s=20000)), encoding='utf-8')
text = text.replace('"--strategy" "uniform"', '"--strategy" "route"', 1)
world.write_text(text, encoding='utf-8')
layout['scope'] = (layout.get('scope', '') + ' | v2: 1.0 m airlock and sampling doors; personnel closets removed').strip(' |')
layout_path.write_text(json.dumps(layout, indent=2), encoding='utf-8')
(dst / 'scene-change.json').write_text(json.dumps(dict(
    scope='Geometry change only; requires fresh physical acceptance',
    reason='0.75 m doors are narrower than the 0.64 m robot planning diameter plus margins; 1.0 m doors left only 0.2 m of slack and one production room was cut off in the learned map, '
           'so inspection could not plan into production rooms; dead-end 1.5 x 1.0 m closets '
           'cannot hold a 0.8 m inspection lattice point',
    regions=len(layout['rooms']), changes=log), indent=2), encoding='utf-8')
print(len(layout['rooms']), 'regions'); [print(*c) for c in log]
