"""Retain the storage, production and receiving wing shown in the user crop."""
import copy
import re
import numpy as np

RETAINED={'W01','W02','W03','SAM','RCV','RTN','REJ'} | {
    f'{prefix}{i:02d}' if prefix=='P' else f'{prefix}{i}'
    for prefix in ('P','PAL','MAL') for i in range(1,6)}
RECTANGLES=((-25.5,0.,.5,6.5),(-25.5,-2.,6.5,11.))
OUTLINE=((-25.5,.5),(0.,.5),(0.,6.5),(-2.,6.5),(-2.,11.),(-25.5,11.))


def retain_screenshot_rooms(world,layout):
    from tools.make_half_size_factory import nodes,field,direct,fmt,rotation
    from tools.remove_factory_outer_roads import remove_outer_roads
    layout=copy.deepcopy(layout)
    layout['rooms']=[room for room in layout['rooms'] if room['code'] in RETAINED]
    if {r['code'] for r in layout['rooms']}!=RETAINED:raise ValueError('Missing requested rooms')
    edits=[];removed=[];floor_inserted=False
    for node in nodes(world):
        parent=node['parent']
        turn=field(world,node,'rotation',4)
        parent_rotation=parent['world_rotation'] if parent else np.eye(3)
        node['world_rotation']=parent_rotation @ (rotation(turn[2]) if turn else np.eye(3))
        position=field(world,node,'translation',3)
        node['world_position']=(parent['world_position'] if parent else np.zeros(3))+parent_rotation @ (position[2] if position else np.zeros(3))
        node['robot']=node['kind']=='Pioneer3dx' or bool(parent and parent['robot'])
        if any(a<=node['start']<b for a,b in removed):continue
        name=re.search(r'\bname\s+"([^"]+)"',direct(world,node))
        name=name[1] if name else ''
        if node['kind']=='Pioneer3dx':
            edits.append((*position[:2],'-17 5.75 0.0975'))
            continue
        if node['robot']:continue
        if node['kind']=='Viewpoint':
            view=field(world,node,'position',3)
            if view:edits.append((*view[:2],'-17 5.75 12'))
            continue
        if name.startswith('indoor_outline_'):
            edits.append((node['start'],node['end'],''));removed.append((node['start'],node['end']));continue
        if name.startswith('indoor_floor_'):
            text='Floor { translation -14 0 0 size 28 28 }' if not floor_inserted else ''
            floor_inserted=True
            edits.append((node['start'],node['end'],text));removed.append((node['start'],node['end']));continue
        if node['kind'] not in ('Solid','SolidBox') or position is None:continue
        if node['kind']=='SolidBox' and name.startswith('wall_'):
            size=field(world,node,'size',3);p=position[2];s=size[2]
            if p[1]+s[1]/2<.455:
                edits.append((node['start'],node['end'],''));removed.append((node['start'],node['end']))
            elif p[1]-s[1]/2<.455:
                low=.455;high=p[1]+s[1]/2
                edits.extend([(*position[:2],fmt([p[0],(low+high)/2,p[2]])),
                              (*size[:2],fmt([s[0],high-low,s[2]]))])
        elif node['world_position'][1]<.45:
            edits.append((node['start'],node['end'],''));removed.append((node['start'],node['end']))
    for start,end,value in sorted(edits,reverse=True):world=world[:start]+value+world[end:]
    layout['robot_start']=[-17.,5.75,.0975]
    layout['doors']=[door for door in layout['doors'] if
                     (door['coord']>.5 if door['orientation']=='h' else door['lo']>=.5)]
    for branch in ('tablet_branch','capsule_branch'):
        layout[branch]=[code for code in layout.get(branch,[]) if code in RETAINED]
    world,layout=remove_outer_roads(world,layout,rectangles=RECTANGLES,outline=OUTLINE,expected_regions=22)
    layout['scope']='Screenshot-selected factory wing; 22 regions including production airlocks; no exterior roads'
    return world,layout
