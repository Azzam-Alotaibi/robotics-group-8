"""Create an isolated half-width, half-length factory with unchanged robot calibration.

Run from the checkout root: python tools/make_half_size_factory.py --output PATH
The original world and its active simulation copies are never modified.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import re
import sys

import numpy as np
from scipy.ndimage import label

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.run_factory_acceptance import prepare
from scripts.run_factory_layout import refresh_manifest

NUMBER = r'[-+]?(?:\d*\.\d+|\d+\.?\d*)(?:[eE][-+]?\d+)?'
TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|#[^\n]*|[A-Za-z_]\w*|[{}]')


def nodes(text):
    """Read node spans without interpreting braces inside comments or strings."""
    result, stack, previous = [], [], None
    for token in TOKEN.finditer(text):
        value = token.group()
        if value.startswith(('#', '"')):
            continue
        if value == '{':
            if previous is None:
                raise ValueError('Missing node type')
            node = dict(kind=previous.group(), start=previous.start(),
                        body=token.end(), parent=stack[-1] if stack else None, children=[])
            if stack:
                stack[-1]['children'].append(node)
            stack.append(node)
            result.append(node)
        elif value == '}':
            stack.pop()['end'] = token.end()
        previous = token
    if stack:
        raise ValueError('Unclosed node')
    return result


def direct(text, node):
    value = list(text[node['body']:node['end']-1])
    for child in node['children']:
        a, b = child['start']-node['body'], child['end']-node['body']
        value[a:b] = ' '*(b-a)
    return ''.join(value)


def field(text, node, name, count):
    pattern = r'\b'+name+r'\s+(' + r'\s+'.join([NUMBER]*count) + r')'
    match = re.search(pattern, direct(text, node))
    if match is None:
        return None
    return (node['body']+match.start(1), node['body']+match.end(1),
            np.array([float(x) for x in match.group(1).split()]))


def rotation(values):
    axis, angle = values[:3], values[3]
    axis = axis/np.linalg.norm(axis)
    cross = np.array([[0., -axis[2], axis[1]], [axis[2], 0., -axis[0]],
                      [-axis[1], axis[0], 0.]])
    return np.eye(3)*math.cos(angle)+(1-math.cos(angle))*np.outer(axis,axis)+math.sin(angle)*cross


def fmt(values):
    return ' '.join(f'{float(x):.10g}' for x in np.atleast_1d(values))


def mesh(kind, radius, height, factors, count=24):
    """Represent a horizontally scaled round primitive without scaling a Solid."""
    vertices = []
    for z in (-height/2, height/2):
        r = 0. if kind == 'Cone' and z > 0 else radius
        vertices += [np.array([r*math.cos(2*math.pi*i/count),
                               r*math.sin(2*math.pi*i/count), z])*factors for i in range(count)]
    faces = [[i, (i+1)%count, (i+1)%count+count, i+count] for i in range(count)]
    faces += [list(reversed(range(count))), list(range(count,2*count))]
    return ('IndexedFaceSet { coord Coordinate { point [ '+
            ', '.join(fmt(v) for v in vertices)+' ] } coordIndex [ '+
            ', '.join(' '.join(map(str,f))+ ' -1' for f in faces)+' ] creaseAngle 0.5 }')


def scale_world(text, scale=.5):
    parsed, edits = nodes(text), []
    for node in parsed:
        parent = node['parent']
        orientation = parent['orientation'] if parent else np.eye(3)
        node['robot'] = node['kind'] == 'Pioneer3dx' or bool(parent and parent['robot'])
        name = re.search(r'\bname\s+"([^"]*)"', direct(text,node))
        node['marker'] = bool(parent and parent['marker']) or bool(name and name[1].startswith('aruco_'))
        turn = field(text,node,'rotation',4)
        node['orientation'] = orientation @ rotation(turn[2]) if turn else orientation
        transform = orientation.T @ np.diag([scale,scale,1.]) @ orientation
        if not np.allclose(transform, np.diag(np.diag(transform)), atol=1e-8):
            raise ValueError('Unsupported tilted translation')
        position = field(text,node,'translation',3)
        # Preserve the robot subtree, including wheel and sensor offsets.
        if position and not (parent and parent['robot']):
            edits.append((*position[:2],fmt(transform @ position[2])))
        view = field(text,node,'position',3) if node['kind']=='Viewpoint' else None
        if view:
            edits.append((*view[:2],fmt(view[2]*[scale,scale,1.])))
        if node['robot'] or node['marker']:
            continue
        local = node['orientation'].T @ np.diag([scale,scale,1.]) @ node['orientation']
        if not np.allclose(local, np.diag(np.diag(local)), atol=1e-8):
            raise ValueError('Unsupported tilted geometry')
        factors = np.diag(local)
        if node['kind'] in ('SolidBox','Box','Floor'):
            size = field(text,node,'size',2 if node['kind']=='Floor' else 3)
            if size:
                edits.append((*size[:2],fmt(size[2]*factors[:len(size[2])])))
        elif node['kind'] in ('Cylinder','Cone'):
            radius = field(text,node,'radius' if node['kind']=='Cylinder' else 'bottomRadius',1)
            height = field(text,node,'height',1)
            if radius is None or height is None:
                raise ValueError('Primitive dimensions must be explicit')
            if abs(factors[0]-factors[1]) < 1e-8:
                edits += [(*radius[:2],fmt(radius[2]*factors[0])),
                          (*height[:2],fmt(height[2]*factors[2]))]
            elif 'boundingObject' in text[max(0,node['start']-24):node['start']]:
                # A conservative enclosing box keeps static collision primitives fast.
                dimensions = np.array([2*radius[2][0],2*radius[2][0],height[2][0]])*factors
                edits.append((node['start'],node['end'],'Box { size '+fmt(dimensions)+' }'))
            else:
                edits.append((node['start'],node['end'],mesh(node['kind'],radius[2][0],height[2][0],factors)))
    for start,end,value in sorted(edits,reverse=True):
        text = text[:start]+value+text[end:]
    return text


def scale_layout(layout, scale=.5):
    result = copy.deepcopy(layout)
    result['floor_m'] = [x*scale for x in result['floor_m']]
    if 'floor_center_m' in result:
        result['floor_center_m'] = [x*scale for x in result['floor_center_m']]
    result['robot_start'][:2] = [x*scale for x in result['robot_start'][:2]]
    for room in result['rooms']:
        room['bounds'] = [x*scale for x in room['bounds']]
        room['goal'] = [x*scale for x in room['goal']]
    for door in result['doors']:
        for key in ('coord','lo','hi'):
            door[key] *= scale
    result['scope'] += '; half-length and half-width variant'
    return result


def scale_field(field_config, scale=.5):
    result = copy.deepcopy(field_config)
    for spot in result['hotspots']:
        for key in ('x_m','y_m','radius_m'):
            spot[key] *= scale
    random = result['random_hotspots']
    for key in ('radius_m','margin_m','min_separation_m'):
        random[key] *= scale
    random['rooms'] = {code:[[x*scale for x in rect] for rect in rectangles]
                       for code,rectangles in random['rooms'].items()}
    random['obstacles'] = [[x*scale for x in rect] for rect in random['obstacles']]
    return result


def geometry_check(world, layout, radius=.32, resolution=.05):
    """Conservative floor projection of actual colliders; not a runtime verdict."""
    half = np.array(layout['floor_m'])/2
    origin = np.array(layout.get('floor_center_m',[0.,0.]))-half-resolution
    shape = np.ceil((2*half+2*resolution)/resolution).astype(int)
    xx, yy = np.meshgrid(origin[0]+(np.arange(shape[0])+.5)*resolution,
                         origin[1]+(np.arange(shape[1])+.5)*resolution)
    blocked = np.zeros(xx.shape,bool)
    if 'indoor_floor_rectangles_m' in layout:
        supported=np.zeros(xx.shape,bool)
        for xa,xb,ya,yb in layout['indoor_floor_rectangles_m']:
            supported|=(xx>=xa)&(xx<=xb)&(yy>=ya)&(yy<=yb)
        blocked|=~supported
    parsed = nodes(world)
    colliders = 0
    for node in parsed:
        parent = node['parent']
        turn = field(world,node,'rotation',4)
        node['orientation'] = (parent['orientation'] if parent else np.eye(3)) @ (rotation(turn[2]) if turn else np.eye(3))
        position = field(world,node,'translation',3)
        node['position'] = (parent['position'] if parent else np.zeros(3)) + (parent['orientation'] if parent else np.eye(3)) @ (position[2] if position else np.zeros(3))
        node['robot'] = node['kind']=='Pioneer3dx' or bool(parent and parent['robot'])
        is_box = node['kind']=='SolidBox'
        is_primitive = node['kind'] in ('Box','Cylinder') and 'boundingObject' in world[max(0,node['start']-24):node['start']]
        if node['robot'] or not (is_box or is_primitive):
            continue
        size = field(world,node,'size',3)
        if size:
            dimensions = size[2]
        else:
            r, h = field(world,node,'radius',1),field(world,node,'height',1)
            dimensions = np.array([2*r[2][0],2*r[2][0],h[2][0]])
        extent = np.abs(node['orientation']) @ (dimensions/2)
        centre = node['position']
        if centre[2]+extent[2] <= .05 or centre[2]-extent[2] >= .45:
            continue
        dx=np.maximum(abs(xx-centre[0])-extent[0],0)
        dy=np.maximum(abs(yy-centre[1])-extent[1],0)
        blocked |= dx*dx+dy*dy <= (radius+resolution/math.sqrt(2))**2
        colliders += 1
    components,_ = label(~blocked)
    start = np.floor((np.array(layout['robot_start'][:2])-origin)/resolution).astype(int)
    home = int(components[start[1],start[0]])
    seen = components==home if home else np.zeros_like(blocked)
    missing = []
    for room in layout['rooms']:
        a,b,c,d=room['bounds']
        # An interior visit must clear the same 0.35 m boundary band as the audit.
        inside=(xx>a+.35)&(xx<b-.35)&(yy>c+.35)&(yy<d-.35)
        if not (seen&inside).any():
            missing.append(room['code'])
    return dict(scope='Static conservative circular-clearance check only; not full simulation acceptance.',
                grid_resolution_m=float(resolution),assumed_robot_radius_m=float(radius),
                floor_m=layout['floor_m'],room_count=len(layout['rooms']),
                minimum_door_width_m=min(d['hi']-d['lo'] for d in layout['doors']),
                colliders_checked=colliders,spawn_clear=bool(home),
                reachable_rooms=len(layout['rooms'])-len(missing),unreachable_rooms=missing)


def reduce_west_half(world, layout, field_config, marker_ids):
    """Remove the eastern building half, including its signs and furniture.

    Coordinates remain in the original world frame until scale_world runs.
    Walls crossing x=0 are clipped and a physical boundary seals the cut.
    """
    layout=copy.deepcopy(layout)
    retained=[r for r in layout['rooms'] if r['bounds'][1] <= 0]
    codes={r['code'] for r in retained}
    edits=[]
    removed=[]
    for node in nodes(world):
        if any(a<=node['start']<b for a,b in removed):
            continue
        if node['kind'] not in ('Solid','SolidBox','Floor'):
            continue
        position=field(world,node,'translation',3)
        if node['kind']=='Floor':
            size=field(world,node,'size',2)
            edits.append((*size[:2],'56 56'))
            edits.append((node['body'],node['body'],'\n translation -28 0 0\n'))
        elif node['kind']=='SolidBox':
            size=field(world,node,'size',3)
            if position is None or size is None:
                raise ValueError('SolidBox geometry must be explicit')
            x=position[2][0]
            left,right=x-size[2][0]/2,x+size[2][0]/2
            if left>=0:
                removed.append((node['start'],node['end']))
                edits.append((node['start'],node['end'],''))
            elif right>0:
                pos=position[2].copy();pos[0]=left/2
                dims=size[2].copy();dims[0]=-left
                edits += [(*position[:2],fmt(pos)),(*size[:2],fmt(dims))]
        elif position is not None and position[2][0]>=0:
            removed.append((node['start'],node['end']))
            edits.append((node['start'],node['end'],''))
    for start,end,value in sorted(edits,reverse=True):
        world=world[:start]+value+world[end:]
    world+='\nSolidBox { translation 0 0 0.6 name "reduced_east_boundary" size 0.2 56.2 1.2 appearance PBRAppearance { baseColor .35 .4 .45 roughness 1 metalness 0 } }\n'
    layout['rooms']=retained
    layout['doors']=[d for d in layout['doors'] if
        (d['orientation']=='v' and d['coord']<0) or
        (d['orientation']=='h' and d['hi']<=0)]
    layout['floor_m']=[56.,56.]
    layout['floor_center_m']=[-28.,0.]
    for branch in ('tablet_branch','capsule_branch'):
        # These are retained stations, not a claim of a complete manufacturing line.
        layout[branch]=[code for code in layout[branch] if code in codes]
    layout['scope']='Reduced western teaching layout; representative factory regions, not a complete manufacturing process'
    kept_markers={key:room for key,room in marker_ids.items() if room in codes}
    field_config=copy.deepcopy(field_config)
    settings=field_config['random_hotspots']
    settings['rooms_in_use']=[code for code in settings['rooms_in_use'] if code in codes]
    settings['rooms']={code:rects for code,rects in settings['rooms'].items() if code in codes}
    settings['obstacles']=[rect for rect in settings['obstacles'] if rect[1]<=0]
    field_config['hotspots']=[s for s in field_config['hotspots'] if s['x_m']<0]
    return world,layout,field_config,kept_markers


def build(destination, *, reduce_rooms=False, screenshot_rooms=False):
    if screenshot_rooms and not reduce_rooms:
        raise ValueError('Screenshot room selection requires reduce_rooms')
    prepare(destination)
    path=destination/'worlds/experiment.wbt'
    layout_path=destination/'evaluation/plant_layout.json'
    field_path=destination/'config/temperature_field.json'
    world=path.read_text(encoding='utf-8')
    layout=json.loads(layout_path.read_text())
    field_config=json.loads(field_path.read_text())
    if reduce_rooms:
        marker_path=destination/'perception/marker_ids.json'
        world,layout,field_config,markers=reduce_west_half(world,layout,field_config,json.loads(marker_path.read_text()))
        marker_path.write_text(json.dumps(markers,indent=2),encoding='utf-8')
        # The reduced model uses the physically accepted three-room settings.
        # A local belief window is the only map-size adaptation; neither its
        # measurement model nor uncertainty is reset when the window moves.
        active_config='config/inspection_reduced_factory.json'
        world=world.replace('"config/inspection_factory.json"',f'"{active_config}"')
        settings=json.loads((destination/active_config).read_text())
        observer_path=destination/'config/observer.json'
        observer=json.loads(observer_path.read_text())
        observer['limit_s']=settings['exploration']['timeout_s']+settings['inspection']['timeout_s']+30
        observer_path.write_text(json.dumps(observer,indent=2),encoding='utf-8')
        noise_path=destination/'config/noise.json'
        noise_path.write_text(json.dumps(dict(odometry_level='low',lidar_level='low',seed=1),indent=2),encoding='utf-8')
        field_config['sensor_noise_c']=.1
    else:
        active_config='config/inspection_factory.json'
    world=scale_world(world)
    layout=scale_layout(layout)
    if reduce_rooms:
        from tools.remove_factory_outer_roads import remove_outer_roads
        world,layout=remove_outer_roads(world,layout)
        if screenshot_rooms:
            from tools.retain_screenshot_factory import retain_screenshot_rooms
            world,layout=retain_screenshot_rooms(world,layout)
    path.write_text(world,encoding='utf-8')
    layout_path.write_text(json.dumps(layout,indent=2),encoding='utf-8')
    scaled=scale_field(field_config)
    field_path.write_text(json.dumps(scaled,indent=2),encoding='utf-8')
    (destination/'config/experiment_field.json').write_text(json.dumps(scaled,indent=2),encoding='utf-8')
    refresh_manifest(destination)
    result=geometry_check(world,layout)
    runtime_settings=json.loads((destination/active_config).read_text())
    runtime_resolution=runtime_settings.get('map_resolution_m',.2)
    result['runtime_map_resolution_m']=runtime_resolution
    result['active_config']=active_config
    result['configured_grid_static_check']=geometry_check(world,layout,resolution=runtime_resolution)
    result['configured_grid_note']='A conservative circular projection only; orientation-aware body recovery and learned-map errors require physical validation.'
    result['source_world_sha256']=hashlib.sha256((ROOT/'worlds/pharmaceutical_plant_autonomous.wbt').read_bytes()).hexdigest()
    result['robot_and_sensor_geometry']='Unchanged; only robot world x/y start scaled.'
    result['marker_geometry']='Original sign dimensions and installation heights retained.'
    result['scale_xy']=.5
    result['area_ratio']=.25
    result['reduced_rooms']=reduce_rooms
    result['screenshot_room_selection']=screenshot_rooms
    result['area_ratio']=float(np.prod(layout['floor_m'])/(112*56))
    (destination/'geometry-check.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    (destination/'README.txt').write_text(
        'HALF-SIZE FACTORY\nOpen worlds/experiment.wbt in Webots R2025a.\n'
        f"Floor: {layout['floor_m'][0]:g} x {layout['floor_m'][1]:g} m. {len(layout['rooms'])} layout regions retained.\n"
        'Robot, sensor geometry, sign dimensions and installation heights unchanged.\n'+
        (('Runtime matches the accepted three-room low-noise profile; a 12 m local belief window bounds large-map state count.\n'
          'Map cells 0.1 m; travel 0.24 m/s; sampling 0.8 m; five-frame submap; online graph interval 20.\n') if reduce_rooms else
         'Factory runtime settings retained.\n')+
        'Temperature locations/radii and evaluation geometry scaled consistently.\n'
        'This is a new experiment scene; old maps/results cannot be reused.\n'
        'geometry-check.json is a static check, not a successful mission.\n',encoding='utf-8')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--reduce-rooms',action='store_true',help='Physically remove the eastern half, retaining 31 regions')
    parser.add_argument('--screenshot-rooms',action='store_true',help='Keep only the selected storage/production/receiving wing (22 regions)')
    args=parser.parse_args()
    print(json.dumps(build(args.output.resolve(),reduce_rooms=args.reduce_rooms,screenshot_rooms=args.screenshot_rooms),indent=2))
